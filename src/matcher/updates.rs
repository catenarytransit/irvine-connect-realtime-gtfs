use crate::gtfs::GtfsData;
use crate::matcher::history::{VehicleState, VehicleStateManager};
use crate::matcher::proximity::haversine_distance;
use gtfs_realtime::FeedMessage;
use std::time::{SystemTime, UNIX_EPOCH};

const DWELL_ENTER_RADIUS_METERS: f64 = 45.0;
const DWELL_EXIT_RADIUS_METERS: f64 = 70.0;
const DWELL_EVIDENCE_WINDOW_SECS: u64 = 20;
const MIN_DWELL_EVIDENCE_SECS: u64 = 8;
const STATIONARY_MEDIAN_SPEED_MPS: f64 = 1.5;

#[derive(Debug, Clone, Copy, Default)]
struct StopMotionEvidence {
    dwelling: bool,
    departure_timestamp: Option<u64>,
}

pub fn generate_trip_updates(
    gtfs: &GtfsData,
    states: &VehicleStateManager,
    active_ids: &std::collections::HashSet<String>,
) -> FeedMessage {
    let mut feed = FeedMessage::default();

    let current_time = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap()
        .as_secs();

    let mut header = gtfs_realtime::FeedHeader::default();
    header.gtfs_realtime_version = "2.0".to_string();
    header.timestamp = Some(current_time);
    feed.header = header;

    for state in states.all_states() {
        if !active_ids.contains(&state.vehicle_id) || !state.is_fresh(current_time) {
            continue;
        }
        if let Some(trip_id) = &state.assigned_trip_id {
            if let Some(trip_update) =
                generate_single_trip_update(gtfs, state, trip_id, current_time)
            {
                // Filter out stale trip updates
                let trip = &trip_update.trip;
                if let Some(start_date) = &trip.start_date {
                    let now_la = jiff::Timestamp::now()
                        .to_zoned(crate::timezone::get("America/Los_Angeles"));
                    let today = now_la.strftime("%Y%m%d").to_string();
                    let yesterday = now_la
                        .date()
                        .yesterday()
                        .unwrap()
                        .strftime("%Y%m%d")
                        .to_string();
                    let tomorrow = now_la
                        .date()
                        .tomorrow()
                        .unwrap()
                        .strftime("%Y%m%d")
                        .to_string();

                    if *start_date != today && *start_date != yesterday && *start_date != tomorrow {
                        continue;
                    }
                }

                let mut entity = gtfs_realtime::FeedEntity::default();
                entity.id = format!("tu-{}", state.vehicle_id);
                entity.trip_update = Some(trip_update);
                feed.entity.push(entity);
            }
        }
    }

    feed
}

fn generate_single_trip_update(
    gtfs: &GtfsData,
    state: &VehicleState,
    trip_id: &str,
    current_time: u64,
) -> Option<gtfs_realtime::TripUpdate> {
    if !state.is_fresh(current_time) {
        return None;
    }
    let trip = gtfs.get_trip_by_id(trip_id)?;
    let stop_times = &trip.stop_times;
    let date_str = state.assigned_start_date.as_ref()?;

    let mut trip_update = gtfs_realtime::TripUpdate::default();
    let mut trip_descriptor = gtfs_realtime::TripDescriptor::default();
    trip_descriptor.trip_id = Some(trip_id.to_string());
    trip_descriptor.route_id = Some(trip.route_id.clone());
    trip_descriptor.start_date = Some(date_str.clone());
    trip_update.trip = trip_descriptor;

    trip_update.vehicle = Some(gtfs_realtime::VehicleDescriptor {
        id: Some(
            state
                .label
                .clone()
                .unwrap_or_else(|| state.vehicle_id.clone()),
        ),
        label: Some(
            state
                .label
                .clone()
                .unwrap_or_else(|| state.vehicle_id.clone()),
        ),
        ..Default::default()
    });

    // The Viterbi timestamp is an arrival observation. It intentionally stays
    // immutable. Current position history is used separately to infer whether
    // the vehicle is still dwelling or has actually departed.
    let matched_stops = &state.matched_stop_timestamps;
    if matched_stops.len() != stop_times.len() {
        return None;
    }

    let last_visited_idx = matched_stops.iter().rposition(Option::is_some);
    // Do not publish the legacy stop cache before a fresh, physically
    // verified match has established a progress anchor.
    if state.confirmed_progress.is_none() || last_visited_idx.is_none() {
        return None;
    }

    let current_stop_motion = last_visited_idx.and_then(|idx| {
        let arrival_ts = matched_stops[idx]?;
        let coords = trip.stop_coords.get(idx).copied().flatten()?;
        Some(analyze_stop_motion(state, coords, arrival_ts, current_time))
    });

    let mut propagated_delay = 0i32;
    if let Some(idx) = last_visited_idx {
        if let Some(actual_arrival_ts) = matched_stops[idx] {
            let st = &stop_times[idx];
            let arrival_delay = st
                .arrival_time_secs
                .and_then(|sched_secs| get_scheduled_timestamp(date_str, sched_secs).ok())
                .map(|sched_ts| clamp_delay(actual_arrival_ts as i64 - sched_ts as i64))
                .unwrap_or(0);

            propagated_delay = match current_stop_motion {
                Some(motion) if motion.dwelling => {
                    // While the bus remains at the stop, delay must continue to
                    // grow with wall-clock time. This is a physical lower bound:
                    // the vehicle cannot depart before "now".
                    let scheduled_departure = st
                        .departure_time_secs
                        .or(st.arrival_time_secs)
                        .and_then(|secs| get_scheduled_timestamp(date_str, secs).ok());

                    scheduled_departure
                        .map(|sched_ts| {
                            arrival_delay.max(clamp_delay(current_time as i64 - sched_ts as i64))
                        })
                        .unwrap_or(arrival_delay)
                }
                Some(motion) => motion
                    .departure_timestamp
                    .and_then(|departure_ts| {
                        st.departure_time_secs
                            .or(st.arrival_time_secs)
                            .and_then(|secs| get_scheduled_timestamp(date_str, secs).ok())
                            .map(|sched_ts| clamp_delay(departure_ts as i64 - sched_ts as i64))
                    })
                    .unwrap_or(arrival_delay),
                None => arrival_delay,
            };
        }
    }

    // A bus holding between stops has not reached its next stop. Keep
    // predicted future arrivals at or after now without recording a fake visit.
    if let Some(next) = last_visited_idx
        .and_then(|idx| stop_times.iter().skip(idx + 1).find_map(|st| st.arrival_time_secs))
        .and_then(|secs| get_scheduled_timestamp(date_str, secs).ok())
    {
        propagated_delay = propagated_delay.max(clamp_delay(current_time as i64 - next as i64));
    }

    // Build stop time updates
    let mut stop_time_updates = Vec::new();

    // Count stop occurrences to determine if sequence is needed
    let mut stop_counts = std::collections::HashMap::new();
    for st in stop_times {
        *stop_counts.entry(&st.stop_id).or_insert(0) += 1;
    }

    for (i, st) in stop_times.iter().enumerate() {
        let mut stu = gtfs_realtime::trip_update::StopTimeUpdate::default();
        if *stop_counts.get(&st.stop_id).unwrap_or(&0) > 1 {
            stu.stop_sequence = Some(st.sequence);
        }
        stu.stop_id = Some(st.stop_id.clone());

        if matched_stops[i].is_none() && last_visited_idx.is_some_and(|idx| i < idx) {
            // We passed this occurrence without an observed arrival; never
            // publish a synthetic historical event using today's live delay.
            stu.schedule_relationship = Some(
                gtfs_realtime::trip_update::stop_time_update::ScheduleRelationship::NoData as i32,
            );
            stop_time_updates.push(stu);
            continue;
        }
        if let Some(actual_arrival_ts) = matched_stops[i] {
            // Arrival is an immutable observed event. Do not slide it forward
            // merely because the bus continues to sit at the stop.
            let mut arrival_event = gtfs_realtime::trip_update::StopTimeEvent::default();
            arrival_event.time = Some(actual_arrival_ts as i64);

            if let Some(sched_secs) = st.arrival_time_secs {
                if let Ok(sched_ts) = get_scheduled_timestamp(date_str, sched_secs) {
                    arrival_event.delay =
                        Some(clamp_delay(actual_arrival_ts as i64 - sched_ts as i64));
                }
            }
            stu.arrival = Some(arrival_event);

            let motion = trip
                .stop_coords
                .get(i)
                .copied()
                .flatten()
                .map(|coords| analyze_stop_motion(state, coords, actual_arrival_ts, current_time))
                .unwrap_or_default();

            let is_current_stop = last_visited_idx == Some(i);
            let mut departure_event = gtfs_realtime::trip_update::StopTimeEvent::default();

            if is_current_stop && motion.dwelling {
                // We do not know the eventual departure yet. Publish the
                // earliest physically possible departure (now) and the matching
                // delay lower bound. This value advances every feed refresh.
                let sched_secs = st.departure_time_secs.or(st.arrival_time_secs);
                if let Some(sched_secs) = sched_secs {
                    if let Ok(sched_ts) = get_scheduled_timestamp(date_str, sched_secs) {
                        let departure_delay = propagated_delay
                            .max(clamp_delay(current_time as i64 - sched_ts as i64));
                        departure_event.delay = Some(departure_delay);
                        departure_event.time = Some(sched_ts as i64 + departure_delay as i64);
                    }
                }
            } else if let Some(departure_ts) = motion.departure_timestamp {
                departure_event.time = Some(departure_ts as i64);
                let sched_secs = st.departure_time_secs.or(st.arrival_time_secs);
                if let Some(sched_secs) = sched_secs {
                    if let Ok(sched_ts) = get_scheduled_timestamp(date_str, sched_secs) {
                        departure_event.delay =
                            Some(clamp_delay(departure_ts as i64 - sched_ts as i64));
                    }
                }
            } else {
                // We have an observed arrival but insufficient evidence for a
                // distinct departure. Preserve the old behavior as a fallback.
                departure_event.time = Some(actual_arrival_ts as i64);
                let sched_secs = st.departure_time_secs.or(st.arrival_time_secs);
                if let Some(sched_secs) = sched_secs {
                    if let Ok(sched_ts) = get_scheduled_timestamp(date_str, sched_secs) {
                        departure_event.delay =
                            Some(clamp_delay(actual_arrival_ts as i64 - sched_ts as i64));
                    }
                }
            }
            stu.departure = Some(departure_event);
        } else {
            // Future stop: propagate the best current departure-delay estimate.
            let mut arrival_event = gtfs_realtime::trip_update::StopTimeEvent::default();
            arrival_event.delay = Some(propagated_delay);

            if let Some(sched_secs) = st.arrival_time_secs {
                if let Ok(sched_ts) = get_scheduled_timestamp(date_str, sched_secs) {
                    let predicted = (sched_ts as i64 + propagated_delay as i64).max(current_time as i64);
                    arrival_event.time = Some(predicted);
                    arrival_event.delay = Some(clamp_delay(predicted - sched_ts as i64));
                }
            }
            stu.arrival = Some(arrival_event);

            let mut departure_event = gtfs_realtime::trip_update::StopTimeEvent::default();
            departure_event.delay = Some(propagated_delay);

            if let Some(sched_secs) = st.departure_time_secs {
                if let Ok(sched_ts) = get_scheduled_timestamp(date_str, sched_secs) {
                    let predicted = (sched_ts as i64 + propagated_delay as i64).max(current_time as i64);
                    departure_event.time = Some(predicted);
                    departure_event.delay = Some(clamp_delay(predicted - sched_ts as i64));
                }
            } else if let Some(sched_secs) = st.arrival_time_secs {
                if let Ok(sched_ts) = get_scheduled_timestamp(date_str, sched_secs) {
                    let predicted = (sched_ts as i64 + propagated_delay as i64).max(current_time as i64);
                    departure_event.time = Some(predicted);
                    departure_event.delay = Some(clamp_delay(predicted - sched_ts as i64));
                }
            }
            stu.departure = Some(departure_event);
        }

        stu.schedule_relationship = Some(
            gtfs_realtime::trip_update::stop_time_update::ScheduleRelationship::Scheduled as i32,
        );
        stop_time_updates.push(stu);
    }

    trip_update.stop_time_update = stop_time_updates;
    Some(trip_update)
}

fn analyze_stop_motion(
    state: &VehicleState,
    stop_coords: (f64, f64),
    arrival_timestamp: u64,
    current_time: u64,
) -> StopMotionEvidence {
    let (stop_lat, stop_lon) = stop_coords;
    let positions: Vec<_> = state
        .position_history
        .iter()
        .filter(|p| p.timestamp >= arrival_timestamp)
        .collect();

    if positions.is_empty() {
        return StopMotionEvidence::default();
    }

    let latest = positions[positions.len() - 1];
    let latest_distance = haversine_distance(latest.lat, latest.lon, stop_lat, stop_lon);

    // Once the vehicle has clearly moved outside the hysteresis radius, treat
    // the final in-radius observation as the departure event. The wider exit
    // radius prevents ordinary GPS jitter from toggling dwell on/off.
    let mut last_inside = None;
    for p in &positions {
        let distance = haversine_distance(p.lat, p.lon, stop_lat, stop_lon);
        if distance <= DWELL_ENTER_RADIUS_METERS {
            last_inside = Some(p.timestamp);
        } else if distance >= DWELL_EXIT_RADIUS_METERS && last_inside.is_some() {
            // First departure from this occurrence is immutable, even if the
            // trip passes the same location again.
            return StopMotionEvidence { dwelling: false, departure_timestamp: last_inside };
        }
    }
    if latest_distance >= DWELL_EXIT_RADIUS_METERS {
        return StopMotionEvidence::default();
    }
    if state.stationary_anchor.as_ref().is_some_and(|anchor| {
        haversine_distance(anchor.lat, anchor.lon, stop_lat, stop_lon) <= DWELL_ENTER_RADIUS_METERS
    }) {
        return StopMotionEvidence { dwelling: true, departure_timestamp: None };
    }
    if latest_distance > DWELL_ENTER_RADIUS_METERS {
        return StopMotionEvidence::default();
    }

    let window_start = current_time.saturating_sub(DWELL_EVIDENCE_WINDOW_SECS);
    let recent: Vec<_> = positions
        .iter()
        .copied()
        .filter(|p| p.timestamp >= window_start)
        .collect();

    let observed_duration = recent
        .first()
        .zip(recent.last())
        .map(|(first, last)| last.timestamp.saturating_sub(first.timestamp))
        .unwrap_or(0);

    if recent.len() < 3 || observed_duration < MIN_DWELL_EVIDENCE_SECS {
        return StopMotionEvidence::default();
    }

    let mut speeds = Vec::with_capacity(recent.len().saturating_sub(1));
    for pair in recent.windows(2) {
        let dt = pair[1].timestamp.saturating_sub(pair[0].timestamp);
        if dt == 0 {
            continue;
        }
        let distance = haversine_distance(pair[0].lat, pair[0].lon, pair[1].lat, pair[1].lon);
        speeds.push(distance / dt as f64);
    }

    if speeds.is_empty() {
        return StopMotionEvidence::default();
    }

    speeds.sort_by(|a, b| a.total_cmp(b));
    let median_speed = if speeds.len() % 2 == 0 {
        let upper = speeds.len() / 2;
        (speeds[upper - 1] + speeds[upper]) / 2.0
    } else {
        speeds[speeds.len() / 2]
    };

    StopMotionEvidence {
        dwelling: median_speed <= STATIONARY_MEDIAN_SPEED_MPS,
        departure_timestamp: None,
    }
}

fn clamp_delay(delay: i64) -> i32 {
    delay.clamp(i32::MIN as i64, i32::MAX as i64) as i32
}

fn get_scheduled_timestamp(date_str: &str, secs_since_midnight: u32) -> Result<u64, ()> {
    let date = jiff::civil::Date::strptime("%Y%m%d", date_str).map_err(|_| ())?;
    let base = date
        .at(0, 0, 0, 0)
        .to_zoned(crate::timezone::get("America/Los_Angeles"))
        .map_err(|_| ())?;
    let seconds = base
        .timestamp()
        .as_second()
        .checked_add(i64::from(secs_since_midnight))
        .ok_or(())?;
    u64::try_from(seconds).map_err(|_| ())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::matcher::history::VehicleState;

    fn add_position(state: &mut VehicleState, lat: f64, lon: f64, timestamp: u64) {
        state.add_position(lat, lon, None, timestamp);
    }

    #[test]
    fn detects_sustained_dwell_despite_small_gps_jitter() {
        let mut state = VehicleState::new("bus".to_string());
        let stop = (33.650000, -117.830000);

        add_position(&mut state, 33.650000, -117.830000, 1_000);
        add_position(&mut state, 33.650004, -117.830003, 1_005);
        add_position(&mut state, 33.649997, -117.829998, 1_010);
        add_position(&mut state, 33.650003, -117.830002, 1_015);
        add_position(&mut state, 33.650001, -117.830001, 1_020);

        let evidence = analyze_stop_motion(&state, stop, 1_000, 1_020);
        assert!(evidence.dwelling);
        assert_eq!(evidence.departure_timestamp, None);
    }

    #[test]
    fn departure_uses_last_observation_inside_stop_radius() {
        let mut state = VehicleState::new("bus".to_string());
        let stop = (33.650000, -117.830000);

        add_position(&mut state, 33.650000, -117.830000, 2_000);
        add_position(&mut state, 33.650010, -117.830000, 2_005);
        add_position(&mut state, 33.650200, -117.830000, 2_010);
        add_position(&mut state, 33.650800, -117.830000, 2_015);

        let evidence = analyze_stop_motion(&state, stop, 2_000, 2_015);
        assert!(!evidence.dwelling);
        assert_eq!(evidence.departure_timestamp, Some(2_005));
    }

    #[test]
    fn hold_retains_arrival_and_advances_departure_and_next_stop() {
        use crate::gtfs::{GtfsData, Stop, StopTime, Trip};
        use crate::matcher::history::ConfirmedProgress;
        use std::collections::HashMap;
        let date = "20261224";
        let scheduled = 11 * 3600 + 10 * 60;
        let start = get_scheduled_timestamp(date, scheduled + 12 * 60).unwrap();
        let mut stops = HashMap::new();
        let mut stop_times = Vec::new();
        for (idx, lat) in [33.651, 33.65, 33.648].into_iter().enumerate() {
            let id = idx.to_string();
            stops.insert(id.clone(), Stop {
                id: id.clone(), name: id.clone(), lat, lon: -117.83,
            });
            let secs = scheduled - 60 + idx as u32 * 60;
            stop_times.push(StopTime {
                stop_id: id, sequence: idx as u32 + 1,
                arrival_time: String::new(), departure_time: String::new(),
                arrival_time_secs: Some(secs), departure_time_secs: Some(secs),
            });
        }
        let trip = Trip::new("trip".into(), "IC".into(), "weekday".into(),
            "block".into(), stop_times, &stops);
        let gtfs = GtfsData::new(stops, vec![trip], HashMap::new(), vec![0], vec![]);
        let mut state = VehicleState::new("1840".into());
        state.assigned_trip_id = Some("trip".into());
        state.assigned_start_date = Some(date.into());
        state.add_position(33.65, -117.83, None, start);
        state.confirmed_progress = Some(ConfirmedProgress {
            stop_index: 1, position: state.position_history.back().unwrap().clone(),
        });
        state.matched_stop_timestamps = vec![None, Some(start), None];
        for offset in (5..=120).step_by(5) {
            state.add_position(33.65, -117.83, None, start + offset);
        }
        let update = generate_single_trip_update(&gtfs, &state, "trip", start + 120).unwrap();
        let times = &update.stop_time_update;
        assert!(times[0].arrival.is_none()); // unknown historical stop
        assert_eq!(times[1].arrival.as_ref().unwrap().delay, Some(12 * 60));
        assert_eq!(times[1].departure.as_ref().unwrap().delay, Some(14 * 60));
        assert_eq!(times[2].arrival.as_ref().unwrap().delay, Some(14 * 60));
        assert!(generate_single_trip_update(&gtfs, &state, "trip", start + 241).is_none());

        // The bus has departed but is now holding between stations; the
        // previously propagated ETA must not fall behind the current clock.
        for offset in (125..=480).step_by(5) {
            state.add_position(33.649, -117.83, None, start + offset);
        }
        let update = generate_single_trip_update(&gtfs, &state, "trip", start + 480).unwrap();
        assert_eq!(update.stop_time_update[1].arrival.as_ref().unwrap().time, Some(start as i64));
        assert!(update.stop_time_update[2].arrival.as_ref().unwrap().time.unwrap() >= (start + 480) as i64);
        assert!(update.stop_time_update[2].departure.as_ref().unwrap().time.unwrap() >= (start + 480) as i64);
    }

    #[test]
    fn live_dwell_delay_advances_with_wall_clock() {
        let scheduled_departure = 10_000i64;
        let arrival_delay = 30i32;
        let now = 10_300i64;

        let live_delay = arrival_delay.max(clamp_delay(now - scheduled_departure));
        assert_eq!(live_delay, 300);
    }
}

#[cfg(test)]
mod jiff_regressions {
    use super::*;
    #[test]
    fn overnight_stop_times_add_elapsed_seconds_across_dst() {
        let base = get_scheduled_timestamp("20260308", 0).unwrap();
        let expected = "2026-03-08T08:00:00Z"
            .parse::<jiff::Timestamp>()
            .unwrap()
            .as_second() as u64;
        assert_eq!(base, expected);
        assert_eq!(
            get_scheduled_timestamp("20260308", 90_000).unwrap(),
            expected + 90_000
        );
        assert!(get_scheduled_timestamp("invalid", 0).is_err());
    }
}
