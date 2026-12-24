use crate::gtfs::GtfsData;
use crate::matcher::{VehicleStateManager, algorithm, updates};
use prost::Message;
use std::collections::HashSet;
use std::sync::Arc;
use std::time::Duration;
use tokio::sync::RwLock;

const REALTIME_URL: &str =
    "https://passio3.com/irvine/passioTransit/gtfs/realtime/vehiclePositions";
const FETCH_INTERVAL_MS: u64 = 5_000;
const MAX_FAILURE_DELAY_MS: u64 = 60_000;

pub async fn run_fetcher(
    gtfs: Arc<GtfsData>,
    states: Arc<RwLock<VehicleStateManager>>,
    current_feed: Arc<RwLock<Option<gtfs_realtime::FeedMessage>>>,
    trip_updates_feed: Arc<RwLock<Option<gtfs_realtime::FeedMessage>>>,
) {
    println!(
        "Starting realtime fetcher, polling every {}ms",
        FETCH_INTERVAL_MS
    );
    let client = match reqwest::Client::builder()
        .no_proxy()
        .connect_timeout(Duration::from_secs(5))
        .timeout(Duration::from_secs(15))
        .build()
    {
        Ok(client) => client,
        Err(e) => {
            eprintln!("Failed to build direct HTTP client: {e:#?}");
            return;
        }
    };
    println!("Using direct HTTP connection to Passio");
    let mut delay_ms = FETCH_INTERVAL_MS;

    let mut current_iteration = 0;
    let mut previous_active_ids = HashSet::new();

    loop {
        let now_utc = jiff::Timestamp::now();
        let current_california_local_time =
            now_utc.to_zoned(crate::timezone::get("America/Los_Angeles"));
        let hour: u32 = current_california_local_time.hour() as u32;

        if hour < 5 || hour > 23 {
            //dont do anything this early

            tokio::time::sleep(Duration::from_millis(10000)).await;
        } else {
            match fetch_and_process(
                &client,
                &gtfs,
                &states,
                &current_feed,
                &trip_updates_feed,
                &mut previous_active_ids,
            )
            .await
            {
                Ok(count) => {
                    println!("Processed {} vehicles", count);
                    delay_ms = FETCH_INTERVAL_MS;
                }
                Err(e) => {
                    let rate_limited = e
                        .downcast_ref::<reqwest::Error>()
                        .and_then(reqwest::Error::status)
                        == Some(reqwest::StatusCode::TOO_MANY_REQUESTS);
                    delay_ms = if rate_limited {
                        MAX_FAILURE_DELAY_MS
                    } else {
                        (delay_ms * 2).min(MAX_FAILURE_DELAY_MS)
                    };
                    eprintln!("Direct fetch error (retry in {delay_ms}ms): {e:#?}");
                }
            }
        }

        current_iteration += 1;
        if current_iteration % 10 == 0 {
            let state_manager = states.read().await;
            if let Err(e) = state_manager.save("vehicle_state.json") {
                eprintln!("Failed to save vehicle state: {}", e);
            } else {
                println!("Saved vehicle state");
            }
        }

        tokio::time::sleep(Duration::from_millis(delay_ms)).await;
    }
}

async fn fetch_and_process(
    client: &reqwest::Client,
    gtfs: &GtfsData,
    states: &RwLock<VehicleStateManager>,
    current_feed: &RwLock<Option<gtfs_realtime::FeedMessage>>,
    trip_updates_feed: &RwLock<Option<gtfs_realtime::FeedMessage>>,
    previous_active_ids: &mut HashSet<String>,
) -> Result<usize, Box<dyn std::error::Error + Send + Sync>> {
    let response = client.get(REALTIME_URL).send().await?.error_for_status()?;

    let bytes = response.bytes().await?;

    let feed = gtfs_realtime::FeedMessage::decode(bytes.as_ref())?;

    let timestamp = feed.header.timestamp.unwrap_or_else(|| {
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_secs()
    });

    let mut new_entities = Vec::new();
    let mut vehicle_count = 0;
    let mut active_ids = HashSet::new();

    {
        let mut state_manager = states.write().await;

        // Pass 1: Update positions and stops for all vehicles.
        // Exact duplicate snapshots are ignored so a repeated upstream feed does not
        // trigger another full global match.
        let mut any_position_changed = state_manager.all_states().any(|state| {
            state.assigned_trip_id.is_some() && state.matched_stop_timestamps.is_empty()
        });
        for entity in &feed.entity {
            if let Some(vehicle) = &entity.vehicle {
                if let Some(position) = &vehicle.position {
                    let vehicle_ref = vehicle.vehicle.as_ref();
                    let label = vehicle_ref.and_then(|v| v.label.clone());
                    let source_id = vehicle_ref.and_then(|v| v.label.clone());

                    let vehicle_id = label.clone().unwrap_or_else(|| entity.id.clone());

                    let state = state_manager.get_or_create(&vehicle_id);

                    // Update static info
                    if state.label.is_none() && label.is_some() {
                        state.label = label;
                    }
                    if state.source_id.is_none() && source_id.is_some() {
                        state.source_id = source_id;
                    }

                    // Vehicle-specific timestamps distinguish a fresh GPS fix
                    // from a repeated position in a newly timestamped feed.
                    let observation_timestamp = vehicle.timestamp.filter(|&ts| ts != 0).unwrap_or(timestamp);
                    let now = std::time::SystemTime::now()
                        .duration_since(std::time::UNIX_EPOCH)
                        .unwrap_or_default().as_secs();
                    if !position.latitude.is_finite() || !position.longitude.is_finite()
                        || position.latitude.abs() > 90.0 || position.longitude.abs() > 180.0
                        || observation_timestamp > now.saturating_add(30)
                        || now.saturating_sub(observation_timestamp)
                            > crate::matcher::history::MAX_TELEMETRY_AGE_SECS
                    {
                        continue;
                    }
                    active_ids.insert(vehicle_id.clone());
                    any_position_changed |= algorithm::update_vehicle_state(
                        state,
                        position.latitude as f64,
                        position.longitude as f64,
                        position.bearing,
                        observation_timestamp,
                        gtfs,
                    );
                }
            }
        }

        // Pass 2: Perform global assignment only when at least one observation changed.
        // An unchanged observation can still accompany a changed active
        // fleet. Use the current snapshot, not every saved vehicle state.
        if any_position_changed || *previous_active_ids != active_ids {
            algorithm::perform_global_assignment(&mut state_manager, gtfs, &active_ids);
        }
        *previous_active_ids = active_ids.clone();

        // Pass 3: Construct new feed entities with assigned trips
        for entity in &feed.entity {
            if let Some(vehicle) = &entity.vehicle {
                // Re-derive ID to look up state
                let vehicle_id = vehicle
                    .vehicle
                    .as_ref()
                    .and_then(|v| v.label.clone())
                    .unwrap_or_else(|| entity.id.clone());

                if let Some(state) = state_manager.get(&vehicle_id) {
                    let now = std::time::SystemTime::now()
                        .duration_since(std::time::UNIX_EPOCH)
                        .unwrap_or_default().as_secs();
                    if !active_ids.contains(&vehicle_id) || !state.is_fresh(now) {
                        continue;
                    }
                    let new_vehicle = create_enhanced_vehicle(vehicle, state, gtfs);

                    new_entities.push(gtfs_realtime::FeedEntity {
                        id: entity.id.clone(),
                        is_deleted: entity.is_deleted,
                        trip_update: None,
                        vehicle: Some(new_vehicle),
                        alert: None,
                        shape: None,
                        stop: None,
                        trip_modifications: None,
                    });

                    vehicle_count += 1;
                }
            }
        }
    }

    let new_feed = gtfs_realtime::FeedMessage {
        header: gtfs_realtime::FeedHeader {
            gtfs_realtime_version: "2.0".to_string(),
            incrementality: Some(0),
            timestamp: Some(timestamp),
            feed_version: None,
        },
        entity: new_entities,
    };

    {
        let mut feed_lock = current_feed.write().await;
        *feed_lock = Some(new_feed);
    }

    // Generate Trip Updates
    {
        let state_manager = states.read().await;

        let updates_msg = updates::generate_trip_updates(&gtfs, &state_manager, &active_ids);
        let mut updates_lock = trip_updates_feed.write().await;
        *updates_lock = Some(updates_msg);
    }

    Ok(vehicle_count)
}

fn create_enhanced_vehicle(
    original: &gtfs_realtime::VehiclePosition,
    state: &crate::matcher::history::VehicleState,
    gtfs: &GtfsData,
) -> gtfs_realtime::VehiclePosition {
    // The upstream feed and our static GTFS can use different stop IDs and
    // sequences. Publish progress from the same matcher as TripUpdates.
    let matched_trip = state.confirmed_progress.as_ref()
        .and_then(|_| state.assigned_trip_id.as_deref())
        .and_then(|id| gtfs.get_trip_by_id(id));
    let trip = matched_trip.map(|matched| gtfs_realtime::TripDescriptor {
        trip_id: Some(matched.trip_id.clone()),
        route_id: Some(matched.route_id.clone()),
        direction_id: None,
        start_time: None,
        start_date: state.assigned_start_date.clone(),
        schedule_relationship: None,
        modified_trip: None,
    });

    let vehicle = original
        .vehicle
        .as_ref()
        .map(|v| gtfs_realtime::VehicleDescriptor {
            id: v.label.clone(),
            label: v.label.clone(),
            license_plate: v.license_plate.clone(),
            wheelchair_accessible: v.wheelchair_accessible,
        });

    let (current_stop_sequence, stop_id, current_status) = matched_trip
        .zip(state.confirmed_progress.as_ref())
        .and_then(|(trip, progress)| {
            use gtfs_realtime::vehicle_position::VehicleStopStatus;
            let dwelling = state.stationary_anchor.as_ref().is_some_and(|anchor| {
                trip.stop_coords.get(progress.stop_index).copied().flatten()
                    .is_some_and(|(lat, lon)| {
                        crate::matcher::proximity::haversine_distance(anchor.lat, anchor.lon, lat, lon) <= 45.0
                    })
            });
            let idx = if dwelling { progress.stop_index } else { progress.stop_index + 1 };
            trip.stop_times.get(idx).map(|st| {
                let status = if dwelling { VehicleStopStatus::StoppedAt } else { VehicleStopStatus::InTransitTo };
                (Some(st.sequence), Some(st.stop_id.clone()), Some(status as i32))
            })
        }).unwrap_or((None, None, None));

    gtfs_realtime::VehiclePosition {
        trip,
        vehicle,
        position: original.position.clone(),
        current_stop_sequence,
        stop_id,
        current_status,
        timestamp: state.position_history.back().map(|p| p.timestamp),
        congestion_level: original.congestion_level,
        occupancy_status: original.occupancy_status,
        occupancy_percentage: original.occupancy_percentage,
        multi_carriage_details: original.multi_carriage_details.clone(),
    }
}
