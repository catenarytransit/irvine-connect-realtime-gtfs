use crate::gtfs::{GtfsData, Trip};
use crate::matcher::history::{ConfirmedProgress, VehicleState};
use crate::matcher::proximity::{cross_track_distance, find_nearest_stop_on_trip, haversine_distance};
use crate::timezone;
use jiff::{Timestamp, civil::Date};
use std::collections::{HashMap, HashSet, VecDeque};
use std::time::{SystemTime, UNIX_EPOCH};

const MIN_POSITIONS_FOR_MATCHING: usize = 5;
const CONFIDENCE_THRESHOLD: f64 = 0.05;
const STABLE_CONFIDENCE: f64 = 0.15;
const RECOVERY_DISTANCE_METERS: f64 = 200.0;
const TIME_WINDOW_MINUTES: i32 = 90;

const TERMINUS_LAT: f64 = 33.656831556;
const TERMINUS_LON: f64 = -117.732860708;
const TERMINUS_RADIUS_METERS: f64 = 80.0;

// Dynamic thresholds will be used instead of fixed constants where possible
// const LATE_STOP_THRESHOLD: usize = 70;
const EARLY_STOP_THRESHOLD: usize = 15;

const TRANSITION_BONUS: f64 = 1.5;
// const PREVIOUS_TRIP_PENALTY: f64 = 0.8;

#[derive(Debug, Clone, Copy, PartialEq)]
enum TerminusVisitType {
    Arriving,
    Departing,
    Unknown,
}

#[derive(Debug)]
struct TerminusVisit {
    position_idx: usize,
    _timestamp: u64,
    visit_type: TerminusVisitType,
}

struct RawTerminusVisit {
    position_idx: usize,
    timestamp: u64,
}

struct CandidateMatch {
    score: f64,
    vehicle_id: String,
    trip_id: String,
    service_date: String,
    matched_stops: Vec<Option<u64>>,
}

struct FinalAssignment {
    trip_id: String,
    route_id: Option<String>,
    start_date: String,
    score: f64,
    matched_stops: Vec<Option<u64>>,
}

pub fn update_vehicle_state(
    state: &mut VehicleState,
    lat: f64,
    lon: f64,
    bearing: Option<f32>,
    timestamp: u64,
    _gtfs: &GtfsData,
) -> bool {
    state.add_position(lat, lon, bearing, timestamp)
}

pub fn perform_global_assignment(
    state_manager: &mut crate::matcher::VehicleStateManager,
    gtfs: &GtfsData,
    active_ids: &HashSet<String>,
) {
    let now = SystemTime::now().duration_since(UNIX_EPOCH)
        .unwrap_or_default().as_secs();
    perform_global_assignment_at(state_manager, gtfs, now, Some(active_ids));
}

fn perform_global_assignment_at(
    state_manager: &mut crate::matcher::VehicleStateManager,
    gtfs: &GtfsData,
    now: u64,
    active_ids: Option<&HashSet<String>>,
) {
    let mut vehicle_ids: Vec<String> = state_manager
        .all_states()
        .map(|s| s.vehicle_id.clone())
        .collect();
    vehicle_ids.sort();
    for vehicle_id in &vehicle_ids {
        if let Some(state) = state_manager.get_mut(vehicle_id) {
            if !state.is_fresh(now) {
                state.expire_tracking();
            }
        }
    }

    // Absent vehicles must not compete for trips with buses in this snapshot.
    // Keep their history for short dropouts, but exclude them from this solve.
    if let Some(active_ids) = active_ids {
        vehicle_ids.retain(|id| active_ids.contains(id));
    }

    // Reserve established trip instances before MCMF. A stopped vehicle must
    // not lose its assignment merely to increase the number of matched buses.
    let mut reservations = HashMap::<(String, String), String>::new();
    for vehicle_id in &vehicle_ids {
        if vehicle_id.starts_with("20") && vehicle_id.len() == 5 {
            continue;
        }
        let Some(state) = state_manager.get(vehicle_id) else { continue };
        let (Some(trip_id), Some(date), Some(progress)) = (
            &state.assigned_trip_id, &state.assigned_start_date, &state.confirmed_progress
        ) else { continue };
        let Some(trip) = gtfs.get_trip_by_id(trip_id) else { continue };
        if state.trip_confidence < STABLE_CONFIDENCE
            || progress.stop_index >= trip.stop_times.len()
            || state.matched_stop_timestamps.len() != trip.stop_times.len()
        {
            continue;
        }
        // At the terminal, release only once the vehicle actually moves away.
        // Elsewhere, retain the trip as long as recent observations are
        // compatible with its remaining route; recovery is still possible.
        if state.stationary_anchor.is_none() && !recent_progress_compatible(state, trip) {
            continue;
        }
        let key = (trip_id.clone(), date.clone());
        reservations.entry(key).or_insert_with(|| vehicle_id.clone());
    }

    let mut all_matches: Vec<CandidateMatch> = Vec::new();
    let mut fallback_routes = HashMap::new();
    let mut vehicle_candidates_log: HashMap<String, Vec<(String, f64)>> = HashMap::new();

    // First pass: Find candidates for all vehicles
    for vehicle_id in &vehicle_ids {
        if vehicle_id.starts_with("20") && vehicle_id.len() == 5 {
            continue;
        }

        if let Some(state_ref) = state_manager.get(vehicle_id) {
            if !state_ref.is_fresh(now) {
                continue;
            }
            let reservation = state_ref.assigned_trip_id.as_ref()
                .zip(state_ref.assigned_start_date.as_ref())
                .is_some_and(|(trip, date)| {
                    reservations.get(&(trip.clone(), date.clone())) == Some(vehicle_id)
                });
            if reservation && state_ref.stationary_anchor.is_some() {
                all_matches.push(CandidateMatch {
                    score: state_ref.trip_confidence,
                    vehicle_id: vehicle_id.clone(),
                    trip_id: state_ref.assigned_trip_id.clone().unwrap(),
                    service_date: state_ref.assigned_start_date.clone().unwrap(),
                    matched_stops: state_ref.matched_stop_timestamps.clone(),
                });
                continue;
            }
            let mut state = state_ref.clone();

            // Hide older position history from the algorithm, preserving it only for updates
            let now_ts = state
                .position_history
                .back()
                .map(|p| p.timestamp)
                .unwrap_or(0);
            let cutoff = now_ts
                .saturating_sub(10 * 60)
                .max(state.last_terminus_departure.unwrap_or(0));
            state.position_history.retain(|p| p.timestamp >= cutoff);

            if state.position_history.len() < MIN_POSITIONS_FOR_MATCHING {
                continue;
            }

            let last_pos = match state.position_history.back() {
                Some(p) => p,
                None => continue,
            };

            let la_time = Timestamp::from_second(last_pos.timestamp as i64)
                .ok()
                .map(|ts| ts.to_zoned(timezone::get("America/Los_Angeles")));

            if let Some(now) = la_time {
                let is_weekend = now.weekday().to_monday_zero_offset() >= 5;
                let current_secs = (i32::from(now.hour()) * 3600
                    + i32::from(now.minute()) * 60
                    + i32::from(now.second())) as u32;

                let mut candidates = find_candidate_trips(gtfs, is_weekend, current_secs);

                // Include block neighbors if we have an assigned trip
                if let Some(assigned_id) = &state.assigned_trip_id {
                    // Current assigned
                    if let Some(curr) = gtfs.get_trip_by_id(assigned_id) {
                        if !candidates.iter().any(|t| t.trip_id == curr.trip_id) {
                            candidates.push(curr);
                        }
                    }

                    if let Some(prev) = gtfs.get_previous_trip_in_block(assigned_id) {
                        if !candidates.iter().any(|t| t.trip_id == prev.trip_id) {
                            candidates.push(prev);
                        }
                    }
                    if let Some(next) = gtfs.get_next_trip_in_block(assigned_id) {
                        if !candidates.iter().any(|t| t.trip_id == next.trip_id) {
                            candidates.push(next);
                        }
                    }
                }

                println!(
                    "Found {} candidates for vehicle {}",
                    candidates.len(),
                    vehicle_id
                );

                // 1. Find all raw visits to terminus (trip-independent)
                let raw_terminus_visits = find_raw_terminus_visits(&state);

                for trip in &candidates {
                    if reservation && state.assigned_trip_id.as_deref() != Some(trip.trip_id.as_str()) {
                        continue;
                    }
                    // Classify visits specific to THIS trip
                    let terminus_visits =
                        classify_terminus_visits_for_trip(&state, trip, &raw_terminus_visits);
                    let segment_start = find_segment_boundary(&terminus_visits);

                    let (mut score, transition_detected, matched_stops) =
                        score_trip_with_segmentation(&state, trip, segment_start, &terminus_visits);

                    if reservation && state.assigned_trip_id.as_deref() == Some(trip.trip_id.as_str()) {
                        score = score.max(state.trip_confidence);
                    }
                    if score > 0.0 {
                        // Stability bonus for staying on same trip
                        if !reservation && state.assigned_trip_id.as_deref() == Some(&trip.trip_id) {
                            score = (score + 0.05).min(1.0);
                        }

                        // Transition bonus
                        if transition_detected {
                            if let Some(prev_in_block) =
                                gtfs.get_previous_trip_in_block(&trip.trip_id)
                            {
                                if state.assigned_trip_id.as_deref() == Some(&prev_in_block.trip_id)
                                    || state.previous_trip_id.as_deref()
                                        == Some(&prev_in_block.trip_id)
                                {
                                    score *= TRANSITION_BONUS;
                                }
                            }
                        }

                        // Penalize previous trip in block if we see early stops of next trip
                        if let Some(next_in_block) = gtfs.get_next_trip_in_block(&trip.trip_id) {
                            if history_shows_early_stops(&state, &next_in_block, segment_start) {
                                println!(
                                    "Vehicle {} - Penalizing {} (history shows next trip {})",
                                    vehicle_id, trip.trip_id, next_in_block.trip_id
                                );
                            }
                        }

                        println!(
                            "Vehicle {} - Trip {} score: {:.3}{}",
                            vehicle_id,
                            trip.trip_id,
                            score,
                            if transition_detected {
                                " [TRANSITION]"
                            } else {
                                ""
                            }
                        );

                        // Calculate correct start date based on service day logic
                        let trip_start_mins = trip.start_time_minutes().unwrap_or(0);
                        let current_mins =
                            (i32::from(now.hour()) * 60 + i32::from(now.minute())) as u32;

                        // If trip starts late (e.g. 25:00) and it's early (e.g. 01:00),
                        // then delta is large positive (25*60 - 1*60 = 24*60 = 1440).
                        // If trip starts early (e.g. 00:05) and it's late (e.g. 23:55),
                        // then delta is large negative (5 - 23*55 = -1430).

                        let delta = trip_start_mins as i32 - current_mins as i32;

                        let service_date = if state.assigned_trip_id.as_deref() == Some(trip.trip_id.as_str())
                            && state.confirmed_progress.is_some() {
                            state.assigned_start_date.clone().unwrap_or_else(|| now.strftime("%Y%m%d").to_string())
                        } else if delta > 720 {
                            // More than 12 hours ahead -> Previous Day (e.g. 25:00 trip at 01:00)
                            now.date()
                                .yesterday()
                                .unwrap()
                                .strftime("%Y%m%d")
                                .to_string()
                        } else if delta < -720 {
                            // More than 12 hours behind -> Next Day (e.g. 00:05 trip at 23:55)
                            now.date()
                                .tomorrow()
                                .unwrap()
                                .strftime("%Y%m%d")
                                .to_string()
                        } else {
                            now.strftime("%Y%m%d").to_string()
                        };

                        all_matches.push(CandidateMatch {
                            score,
                            vehicle_id: vehicle_id.clone(),
                            trip_id: trip.trip_id.clone(),
                            service_date,
                            matched_stops,
                        });

                        vehicle_candidates_log
                            .entry(vehicle_id.clone())
                            .or_default()
                            .push((trip.trip_id.clone(), score));

                        // Store route hint
                        let route_hint = trip.route_id.clone();
                        fallback_routes
                            .entry(vehicle_id.clone())
                            .and_modify(|r| {
                                if score > 0.5 {
                                    *r = route_hint.clone();
                                }
                            })
                            .or_insert(route_hint);
                    }
                }
            }
        }
    }

    // Reserved trip instances are exclusive even when a second bus is
    // closer to them. Reject below-threshold edges before solving, not after.
    all_matches.retain(|candidate| {
        candidate.score >= CONFIDENCE_THRESHOLD
            && reservations.get(&(candidate.trip_id.clone(), candidate.service_date.clone()))
                .is_none_or(|id| id == &candidate.vehicle_id)
    });

    // Min-Cost Max-Flow Assignment
    let mut unique_trips = HashSet::new();
    let mut vehicle_map = HashMap::new();
    let mut trip_map = HashMap::new();
    let mut vehicle_list = Vec::new();
    let mut trip_list = Vec::new();

    for candidate in &all_matches {
        let v = &candidate.vehicle_id;
        if !vehicle_map.contains_key(v) {
            vehicle_map.insert(v.clone(), vehicle_list.len());
            vehicle_list.push(v.clone());
        }
        let trip_key = (candidate.trip_id.clone(), candidate.service_date.clone());
        if !unique_trips.contains(&trip_key) {
            unique_trips.insert(trip_key.clone());
            trip_map.insert(trip_key.clone(), trip_list.len());
            trip_list.push(trip_key);
        }
    }

    let num_vehicles = vehicle_list.len();
    let num_trips = trip_list.len();
    if num_vehicles > 0 && num_trips > 0 {
        let source = 0;
        let sink = num_vehicles + num_trips + 1;
        let capacity = sink + 1;

        let mut mcmf = MinCostMaxFlow::new(capacity);

        // Edges from Source to Vehicles
        for i in 0..num_vehicles {
            mcmf.add_edge(source, i + 1, 1, 0);
        }

        // Edges from Trips to Sink
        for i in 0..num_trips {
            mcmf.add_edge(num_vehicles + i + 1, sink, 1, 0);
        }

        // Edges from Vehicles to Trips
        for candidate in &all_matches {
            if let Some(&v_idx) = vehicle_map.get(&candidate.vehicle_id) {
                if let Some(&t_idx) =
                    trip_map.get(&(candidate.trip_id.clone(), candidate.service_date.clone()))
                {
                    // Cost = -(Base + Score) * 1000
                    // Base = 1000 to prioritize assignment count
                    let cost = -((1000.0 + candidate.score) * 1000.0) as i64;
                    mcmf.add_edge(v_idx + 1, num_vehicles + t_idx + 1, 1, cost);
                }
            }
        }

        mcmf.solve(source, sink);

        let mut assigned_vehicles = HashSet::new();
        let mut assigned_trips = HashSet::new();
        let mut final_assignments = HashMap::new();

        // Extract assignments
        for v_idx in 0..num_vehicles {
            for edge in &mcmf.graph[v_idx + 1] {
                if edge.to > num_vehicles && edge.to <= num_vehicles + num_trips && edge.flow > 0 {
                    let t_idx = edge.to - num_vehicles - 1;
                    let vehicle_id = &vehicle_list[v_idx];
                    let (trip_id, date) = &trip_list[t_idx];

                    let candidate = all_matches.iter().find(|candidate| {
                        candidate.vehicle_id == *vehicle_id
                            && candidate.trip_id == *trip_id
                            && candidate.service_date == *date
                    });

                    if let Some(candidate) = candidate {
                        if candidate.score < CONFIDENCE_THRESHOLD {
                            continue;
                        }

                        assigned_vehicles.insert(vehicle_id.clone());
                        assigned_trips.insert((trip_id.clone(), date.clone()));
                        let route_id = gtfs.get_trip_by_id(trip_id).map(|t| t.route_id.clone());

                        final_assignments.insert(
                            vehicle_id.clone(),
                            FinalAssignment {
                                trip_id: trip_id.clone(),
                                route_id,
                                start_date: date.clone(),
                                score: candidate.score,
                                matched_stops: candidate.matched_stops.clone(),
                            },
                        );
                        println!(
                            "Assigned {} to {} (score {:.3}) via MCMF",
                            vehicle_id, trip_id, candidate.score
                        );
                    }
                }
            }
        }

        // Spatial Fallback (for unassigned vehicles)
        for vehicle_id in &vehicle_ids {
            if assigned_vehicles.contains(vehicle_id) {
                continue;
            }

            if let Some(state) = state_manager.get(vehicle_id) {
                if !state.is_fresh(now) {
                    continue;
                }
                if reservations.values().any(|id| id == vehicle_id) {
                    continue;
                }
                if let Some(last_pos) = state.position_history.back() {
                    let la_time = Timestamp::from_second(last_pos.timestamp as i64)
                        .ok()
                        .map(|ts| ts.to_zoned(timezone::get("America/Los_Angeles")));

                    if let Some(now) = la_time {
                        let current_secs = (i32::from(now.hour()) * 3600
                            + i32::from(now.minute()) * 60
                            + i32::from(now.second()))
                            as u32;
                        let is_weekend = now.weekday().to_monday_zero_offset() >= 5;

                        let nearby_stop_ids: Vec<&String> = gtfs
                            .stops
                            .values()
                            .filter(|s| {
                                haversine_distance(last_pos.lat, last_pos.lon, s.lat, s.lon) < 500.0
                            })
                            .map(|s| &s.id)
                            .collect();

                        if !nearby_stop_ids.is_empty() {
                            let active_trips = gtfs.get_active_trips(is_weekend);
                            let mut best_fallback: Option<(&Trip, f64, Vec<Option<u64>>)> = None;

                            for &idx in active_trips {
                                let trip = &gtfs.trips[idx];
                                let date_str = now.strftime("%Y%m%d").to_string();
                                let key = (trip.trip_id.clone(), date_str.clone());
                                if assigned_trips.contains(&key)
                                    || reservations.get(&key).is_some_and(|id| id != vehicle_id)
                                {
                                    continue;
                                }

                                let mut relevant_trip = false;
                                for st in &trip.stop_times {
                                    if nearby_stop_ids.contains(&&st.stop_id) {
                                        if let Some(arr) = st.arrival_time_secs {
                                            if (arr as i32 - current_secs as i32).abs() <= 1200 {
                                                relevant_trip = true;
                                                break;
                                            }
                                        }
                                    }
                                }

                                if relevant_trip {
                                    let raw_visits = find_raw_terminus_visits(state);
                                    let visits =
                                        classify_terminus_visits_for_trip(state, trip, &raw_visits);
                                    let seg = find_segment_boundary(&visits);
                                    let (score, _, matched_stops) =
                                        score_trip_with_segmentation(state, trip, seg, &visits);

                                    if score > 0.05
                                        && best_fallback
                                            .as_ref()
                                            .map_or(true, |(_, best_score, _)| score > *best_score)
                                    {
                                        best_fallback = Some((trip, score, matched_stops));
                                    }
                                }
                            }

                            if let Some((trip, score, matched_stops)) = best_fallback {
                                let date = now.strftime("%Y%m%d").to_string();
                                assigned_vehicles.insert(vehicle_id.clone());
                                assigned_trips.insert((trip.trip_id.clone(), date.clone()));
                                final_assignments.insert(
                                    vehicle_id.clone(),
                                    FinalAssignment {
                                        trip_id: trip.trip_id.clone(),
                                        route_id: Some(trip.route_id.clone()),
                                        start_date: date,
                                        score,
                                        matched_stops,
                                    },
                                );
                                println!(
                                    "Fallback assigned {} to {} (score {:.3})",
                                    vehicle_id, trip.trip_id, score
                                );
                            }
                        }
                    }
                }
            }
        }

        // Apply assignments
        for vehicle_id in &vehicle_ids {
            if let Some(state) = state_manager.get_mut(vehicle_id) {
                state.debug_trip_candidates = vehicle_candidates_log
                    .remove(vehicle_id)
                    .unwrap_or_default();

                if let Some(assignment) = final_assignments.get(vehicle_id) {
                    let trip_id = &assignment.trip_id;
                    let is_same_trip = state.assigned_trip_id.as_ref() == Some(trip_id)
                        && state.assigned_start_date.as_ref() == Some(&assignment.start_date);
                    let is_block_transition = !is_same_trip &&
                        state.assigned_trip_id.as_ref().map_or(false, |curr| {
                            gtfs.get_next_trip_in_block(curr)
                                .map(|n| &n.trip_id == trip_id)
                                .unwrap_or(false)
                        });

                    if is_block_transition {
                        let ts = state
                            .position_history
                            .back()
                            .map(|p| p.timestamp)
                            .unwrap_or(0);
                        state.transition_to_new_trip(trip_id.as_str(), ts);
                        state.route_id = assignment.route_id.clone();
                        state.assigned_start_date = Some(assignment.start_date.clone());
                        state.trip_confidence = assignment.score;
                        apply_confirmed_matches(state, &assignment.matched_stops);
                    } else if !is_same_trip {
                        state.confirmed_progress = None;
                        state.matched_stop_timestamps.clear();
                        state.assigned_trip_id = Some(trip_id.clone());
                        state.route_id = assignment.route_id.clone();
                        state.assigned_start_date = Some(assignment.start_date.clone());
                        state.trip_confidence = assignment.score;
                        apply_confirmed_matches(state, &assignment.matched_stops);
                    } else {
                        state.trip_confidence = assignment.score;
                        // Old persisted caches did not require stop proximity.
                        // Rebuild once from newly verified observations rather
                        // than trusting contradictory historical timestamps.
                        if state.confirmed_progress.is_none() {
                            state.matched_stop_timestamps.clear();
                        }
                        apply_confirmed_matches(state, &assignment.matched_stops);

                        if state.route_id.is_none() {
                            state.route_id = assignment.route_id.clone();
                        }
                    }
                } else {
                    if state.assigned_trip_id.is_some() {
                        println!("Vehicle {} lost assignment", vehicle_id);
                        state.assigned_trip_id = None;
                        state.assigned_start_date = None;
                        state.trip_confidence = 0.0;
                        state.matched_stop_timestamps.clear();
                        state.confirmed_progress = None;
                        if let Some(r) = fallback_routes.get(vehicle_id) {
                            state.route_id = Some(r.clone());
                        }
                    } else if let Some(r) = fallback_routes.get(vehicle_id) {
                        if state.route_id.as_ref() != Some(r) {
                            state.route_id = Some(r.clone());
                        }
                    }
                }
            }
        }
    } else {
        // An empty graph is not evidence that the old assignment remains
        // valid. Keep only independently established reservations.
        for vehicle_id in &vehicle_ids {
            if reservations.values().any(|id| id == vehicle_id) {
                continue;
            }
            if let Some(state) = state_manager.get_mut(vehicle_id) {
                state.clear_for_new_trip();
            }
        }
    }
}

/// Accept only chronological forward stop arrivals. Persist the actual GPS
/// position as the next Viterbi seed, independently of the rolling history.
fn apply_confirmed_matches(state: &mut VehicleState, matches: &[Option<u64>]) {
    if matches.is_empty() {
        return;
    }
    state.merge_matched_stops(matches);
    let Some(idx) = state.matched_stop_timestamps.iter().rposition(Option::is_some) else { return };
    if state.confirmed_progress.as_ref().is_some_and(|p| p.stop_index >= idx) {
        return;
    }
    let timestamp = state.matched_stop_timestamps[idx].unwrap();
    if let Some(position) = state.position_history.iter().find(|p| p.timestamp == timestamp) {
        state.confirmed_progress = Some(ConfirmedProgress { stop_index: idx, position: position.clone() });
    }
}

// Stop-to-stop chords are an approximation (not GTFS shapes). Require
// sustained contradictory motion before releasing a nonterminal reservation.
fn recent_progress_compatible(state: &VehicleState, trip: &Trip) -> bool {
    let Some(progress) = &state.confirmed_progress else { return false };
    let idx = progress.stop_index;
    if idx + 1 >= trip.stop_coords.len() {
        // Completed trip: retain through the dwell, release on departure.
        return state.position_history.back().is_some_and(|p| {
            haversine_distance(p.lat, p.lon, progress.position.lat, progress.position.lon) <= 35.0
        });
    }
    state.position_history.iter().rev().take(3).any(|p| {
        // Only the next few stop intervals are eligible, not a remote
        // occurrence of the same road later in the loop.
        let end = (idx + 5).min(trip.stop_coords.len());
        trip.stop_coords[idx..end].windows(2).any(|pair| {
            match (pair[0], pair[1]) {
                (Some((a_lat, a_lon)), Some((b_lat, b_lon))) => {
                    cross_track_distance(p.lat, p.lon, a_lat, a_lon, b_lat, b_lon).0
                        <= RECOVERY_DISTANCE_METERS
                }
                _ => false
            }
        })
    })
}

/// Find all positions where the vehicle was at or near the terminus (location only)
fn find_raw_terminus_visits(state: &VehicleState) -> Vec<RawTerminusVisit> {
    let mut visits = Vec::new();

    for (idx, pos) in state.position_history.iter().enumerate() {
        let dist = haversine_distance(pos.lat, pos.lon, TERMINUS_LAT, TERMINUS_LON);

        if dist <= TERMINUS_RADIUS_METERS {
            visits.push(RawTerminusVisit {
                position_idx: idx,
                timestamp: pos.timestamp,
            });
        }
    }
    visits
}

/// Classify whether a terminus visit is arriving (end of trip) or departing (start of trip)
/// SPECIFIC to a candidate trip
fn classify_terminus_visits_for_trip(
    state: &VehicleState,
    trip: &Trip,
    raw_visits: &[RawTerminusVisit],
) -> Vec<TerminusVisit> {
    let mut classified = Vec::new();

    // Dynamic threshold: e.g. last 5 stops of the trip
    let late_threshold_idx = trip.stop_times.len().saturating_sub(5);

    for raw in raw_visits {
        // Look at positions before this terminus visit
        let before_late = state
            .position_history
            .iter()
            .take(raw.position_idx)
            .rev()
            .take(5)
            .filter_map(|pos| find_nearest_stop_on_trip(pos.lat, pos.lon, trip).map(|(idx, _)| idx))
            // Check if matched index is 'late' in the trip (near end)
            .any(|idx| idx >= late_threshold_idx);

        // Look at positions after this terminus visit
        let after_early = state
            .position_history
            .iter()
            .skip(raw.position_idx + 1)
            .take(5)
            .filter_map(|pos| find_nearest_stop_on_trip(pos.lat, pos.lon, trip).map(|(idx, _)| idx))
            // Check if matched index is 'early' in the trip (near start)
            .any(|idx| idx > 0 && idx <= EARLY_STOP_THRESHOLD);

        let visit_type = match (before_late, after_early) {
            (true, false) => TerminusVisitType::Arriving,
            (false, true) => TerminusVisitType::Departing,
            (true, true) => TerminusVisitType::Departing, // Transition happening
            (false, false) => TerminusVisitType::Unknown,
        };

        if visit_type != TerminusVisitType::Unknown {
            classified.push(TerminusVisit {
                position_idx: raw.position_idx,
                _timestamp: raw.timestamp,
                visit_type,
            });
        }
    }

    classified
}

/// Find the segment boundary: the index in position_history after which we should score
fn find_segment_boundary(terminus_visits: &[TerminusVisit]) -> Option<usize> {
    // Find the most recent departing terminus visit
    terminus_visits
        .iter()
        .rev()
        .find(|v| v.visit_type == TerminusVisitType::Departing)
        .map(|v| v.position_idx)
}

/// Score a trip using HMM/Viterbi matching on the position history
fn score_trip_with_segmentation(
    state: &VehicleState,
    trip: &Trip,
    segment_start: Option<usize>,
    terminus_visits: &[TerminusVisit],
) -> (f64, bool, Vec<Option<u64>>) {
    if state.position_history.is_empty() || trip.stop_times.is_empty() {
        return (0.0, false, Vec::new());
    }

    let anchor = state.confirmed_progress.as_ref().filter(|p| {
        state.assigned_trip_id.as_deref() == Some(trip.trip_id.as_str())
            && p.stop_index < trip.stop_times.len()
    });
    let start_idx = segment_start.unwrap_or(0);
    let history_slice: Vec<_> = if let Some(anchor) = anchor {
        std::iter::once(&anchor.position)
            .chain(state.position_history.iter().filter(|p| p.timestamp > anchor.position.timestamp))
            .collect()
    } else {
        state.position_history.iter().skip(start_idx).collect()
    };
    if anchor.is_none() {
        if history_slice.len() < MIN_POSITIONS_FOR_MATCHING {
            return (0.0, false, Vec::new());
        }
        // A cold-start stationary fix cannot distinguish the two sides of a
        // loop. Wait for movement instead of inventing a confident arrival.
        let first = history_slice[0];
        if !history_slice.iter().any(|p| {
            haversine_distance(first.lat, first.lon, p.lat, p.lon) > 35.0
        }) {
            return (0.0, false, Vec::new());
        }
    }

    let date_str = if let Some(d) = &state.assigned_start_date {
        d.clone()
    } else {
        if let Some(last_pos) = history_slice.last() {
            Timestamp::from_second(last_pos.timestamp as i64)
                .ok()
                .map(|ts| ts.to_zoned(timezone::get("America/Los_Angeles")))
                .map(|dt| dt.strftime("%Y%m%d").to_string())
                .unwrap_or_else(|| "20240101".to_string())
        } else {
            "20240101".to_string()
        }
    };

    // Run Viterbi matching
    let viterbi_result = crate::matcher::viterbi::viterbi_score_anchored(
        &history_slice, trip, &date_str, anchor
    );

    if viterbi_result.score == 0.0 {
        return (0.0, false, viterbi_result.matched_stops);
    }

    let get_sched_ts = |secs: u32| -> Option<i64> {
        let date = Date::strptime("%Y%m%d", &date_str).ok()?;
        let base = date
            .at(0, 0, 0, 0)
            .to_zoned(timezone::get("America/Los_Angeles"))
            .ok()?;
        base.timestamp().as_second().checked_add(i64::from(secs))
    };

    let stop_times = &trip.stop_times;
    let matched_stops = &viterbi_result.matched_stops;
    let latest_timestamp = history_slice.last().map(|p| p.timestamp).unwrap_or(0);

    let mut weighted_score_sum = 0.0;
    let mut total_weight = 0.0;

    for (idx, ts_opt) in matched_stops.iter().enumerate() {
        if let Some(actual_ts) = ts_opt {
            let st = &stop_times[idx];
            if let Some(sched_secs) = st.arrival_time_secs {
                if let Some(sched_ts) = get_sched_ts(sched_secs) {
                    let delta = *actual_ts as i64 - sched_ts;

                    let seconds_ago = if latest_timestamp > *actual_ts {
                        latest_timestamp - *actual_ts
                    } else {
                        0
                    };

                    let weight = if seconds_ago <= 300 {
                        1.0
                    } else if seconds_ago <= 1200 {
                        1.0 - (0.8 * (seconds_ago - 300) as f64 / 900.0)
                    } else {
                        0.2
                    };

                    let ts_score = if delta >= -300 && delta <= 600 {
                        1.0
                    } else if delta > 600 && delta <= 1800 {
                        0.8
                    } else if delta > 1800 && delta <= 3600 {
                        0.6
                    } else if delta > 3600 && delta <= 7200 {
                        0.1
                    } else if delta >= -600 && delta < -300 {
                        0.5
                    } else if delta < -600 {
                        0.0
                    } else {
                        0.0
                    };

                    weighted_score_sum += ts_score * weight;
                    total_weight += weight;
                }
            }
        }
    }

    let avg_time_score = if total_weight > 0.0 {
        weighted_score_sum / total_weight
    } else {
        0.0
    };

    let transition_detected = detect_transition_signature(state, trip, terminus_visits);

    let has_early_stops = matched_stops
        .iter()
        .enumerate()
        .any(|(i, m)| m.is_some() && i <= EARLY_STOP_THRESHOLD);
    let early_bonus = if has_early_stops && segment_start.is_some() {
        1.2
    } else {
        1.0
    };

    // Combine Viterbi spatial score with time conformance
    let raw_score = viterbi_result.score * avg_time_score * early_bonus;

    (
        raw_score.min(1.0),
        transition_detected,
        viterbi_result.matched_stops,
    )
}

/// Detect if position history shows a transition from previous trip to this trip
fn detect_transition_signature(
    state: &VehicleState,
    trip: &Trip,
    terminus_visits: &[TerminusVisit],
) -> bool {
    // We need at least one terminus visit
    if terminus_visits.is_empty() {
        return false;
    }

    // Find the most recent terminus visit
    let last_terminus = terminus_visits.last().unwrap();

    // Dynamic threshold: e.g. last 5 stops of the trip
    let late_threshold_idx = trip.stop_times.len().saturating_sub(5);

    // Check if positions before terminus matched late stops
    let pre_terminus_late = state
        .position_history
        .iter()
        .take(last_terminus.position_idx)
        .rev()
        .take(10)
        .filter_map(|pos| find_nearest_stop_on_trip(pos.lat, pos.lon, trip).map(|(idx, _)| idx))
        .any(|idx| idx >= late_threshold_idx);

    // Check if positions after terminus match early stops
    let post_terminus_early = state
        .position_history
        .iter()
        .skip(last_terminus.position_idx + 1)
        .take(10)
        .filter_map(|pos| find_nearest_stop_on_trip(pos.lat, pos.lon, trip).map(|(idx, _)| idx))
        .any(|idx| idx > 0 && idx <= EARLY_STOP_THRESHOLD);

    pre_terminus_late && post_terminus_early
}

/// Check if the position history shows early stops of a given trip
fn history_shows_early_stops(
    state: &VehicleState,
    trip: &Trip,
    segment_start: Option<usize>,
) -> bool {
    let start_idx = segment_start.unwrap_or(0);

    state
        .position_history
        .iter()
        .skip(start_idx)
        .filter_map(|pos| find_nearest_stop_on_trip(pos.lat, pos.lon, trip).map(|(idx, _)| idx))
        .any(|idx| idx > 0 && idx <= EARLY_STOP_THRESHOLD)
}

fn find_candidate_trips(gtfs: &GtfsData, is_weekend: bool, current_secs: u32) -> Vec<&Trip> {
    let trip_indices = gtfs.get_active_trips(is_weekend);
    let current_minutes = (current_secs / 60) as i32;

    trip_indices
        .iter()
        .filter_map(|&idx| {
            let trip = &gtfs.trips[idx];
            if let Some(start_mins) = trip.start_time_minutes() {
                let diff = (start_mins as i32 - current_minutes).abs();
                let diff = diff.min(1440 - diff);
                if diff <= TIME_WINDOW_MINUTES
                    || (current_minutes >= start_mins as i32 && diff <= TIME_WINDOW_MINUTES + 60)
                {
                    return Some(trip);
                }
            }
            None
        })
        .collect()
}

#[derive(Clone)]
struct Edge {
    to: usize,
    capacity: i32,
    flow: i32,
    cost: i64,
    reverse_edge: usize,
}

struct MinCostMaxFlow {
    graph: Vec<Vec<Edge>>,
}

impl MinCostMaxFlow {
    fn new(n: usize) -> Self {
        Self {
            graph: vec![Vec::new(); n],
        }
    }

    fn add_edge(&mut self, from: usize, to: usize, capacity: i32, cost: i64) {
        let forward_edge = Edge {
            to,
            capacity,
            flow: 0,
            cost,
            reverse_edge: self.graph[to].len(),
        };
        let backward_edge = Edge {
            to: from,
            capacity: 0,
            flow: 0,
            cost: -cost,
            reverse_edge: self.graph[from].len(),
        };
        self.graph[from].push(forward_edge);
        self.graph[to].push(backward_edge);
    }

    fn solve(&mut self, s: usize, t: usize) -> (i32, i64) {
        let mut total_flow = 0;
        let mut min_cost = 0;
        let n = self.graph.len();

        loop {
            let mut dist = vec![i64::MAX; n];
            let mut parent = vec![None; n];
            let mut edge_from = vec![None; n];
            let mut in_queue = vec![false; n];
            let mut queue = VecDeque::new();

            dist[s] = 0;
            queue.push_back(s);
            in_queue[s] = true;

            while let Some(u) = queue.pop_front() {
                in_queue[u] = false;
                for (i, e) in self.graph[u].iter().enumerate() {
                    if e.capacity > e.flow && dist[e.to] > dist[u].saturating_add(e.cost) {
                        dist[e.to] = dist[u] + e.cost;
                        parent[e.to] = Some(u);
                        edge_from[e.to] = Some(i);
                        if !in_queue[e.to] {
                            queue.push_back(e.to);
                            in_queue[e.to] = true;
                        }
                    }
                }
            }

            if dist[t] == i64::MAX {
                break;
            }

            let mut flow = i32::MAX;
            let mut curr = t;
            while curr != s {
                let p = parent[curr].unwrap();
                let idx = edge_from[curr].unwrap();
                flow = flow.min(self.graph[p][idx].capacity - self.graph[p][idx].flow);
                curr = p;
            }

            total_flow += flow;
            min_cost += flow as i64 * dist[t];
            curr = t;
            while curr != s {
                let p = parent[curr].unwrap();
                let idx = edge_from[curr].unwrap();
                self.graph[p][idx].flow += flow;
                let rev_idx = self.graph[p][idx].reverse_edge;
                self.graph[curr][rev_idx].flow -= flow;
                curr = p;
            }
        }

        (total_flow, min_cost)
    }
}

#[cfg(test)]
mod tests {
    use super::*;


    fn loop_trip() -> GtfsData {
        use crate::gtfs::{Stop, StopTime};
        // Stop 0 (OB) and stop 4 (IB) are on opposite sides of the road,
        // separated by a long loop in route order.
        let coords = [
            (33.65, -117.83010),
            (33.653, -117.83010),
            (33.653, -117.83000),
            (33.651, -117.83000),
            (33.65, -117.83000),
            (33.649, -117.83000),
            (33.648, -117.83000),
        ];
        let mut stops = HashMap::new();
        let mut stop_times = Vec::new();
        for (idx, (lat, lon)) in coords.into_iter().enumerate() {
            let id = idx.to_string();
            stops.insert(id.clone(), Stop { id: id.clone(), name: id.clone(), lat, lon });
            let scheduled = 10 * 3600 + 42 * 60 + idx as u32 * 7 * 60;
            stop_times.push(StopTime {
                stop_id: id,
                sequence: idx as u32 + 1,
                arrival_time: String::new(),
                arrival_time_secs: Some(scheduled),
                departure_time: String::new(),
                departure_time_secs: Some(scheduled),
            });
        }
        let trip = Trip::new("loop".into(), "IC".into(), "weekday".into(), "block".into(), stop_times, &stops);
        let other = Trip::new("other".into(), "IC".into(), "weekday".into(), "other".into(), trip.stop_times.clone(), &stops);
        GtfsData::new(stops, vec![trip, other], HashMap::new(), vec![0, 1], vec![0, 1])
    }

    fn seeded_vehicle(start: u64) -> VehicleState {
        let mut state = VehicleState::new("1840".into());
        state.add_position(33.65, -117.83000, Some(180.0), start);
        state.assigned_trip_id = Some("loop".into());
        state.assigned_start_date = Some("20261224".into());
        state.trip_confidence = 0.4;
        let mut matches = vec![None; 7];
        matches[4] = Some(start);
        apply_confirmed_matches(&mut state, &matches);
        state
    }

    #[test]
    fn retains_inbound_progress_past_rolling_history_and_resumes_forward() {
        let gtfs = loop_trip();
        let start = "2026-12-24T19:22:00Z".parse::<Timestamp>().unwrap().as_second() as u64;
        let mut state = seeded_vehicle(start);
        for offset in (5..=20 * 60).step_by(5) {
            // GPS jitter towards the outbound lane must not reset route progress.
            state.add_position(33.65, -117.83004, None, start + offset);
        }
        assert!(state.stationary_anchor.is_some());
        // Simulate a process restart with the serialized state.
        let state: VehicleState = serde_json::from_str(&serde_json::to_string(&state).unwrap()).unwrap();
        let mut manager = crate::matcher::VehicleStateManager::mock_with_state(state);
        perform_global_assignment_at(&mut manager, &gtfs, start + 20 * 60, None);
        let state = manager.get("1840").unwrap();
        assert_eq!(state.assigned_trip_id.as_deref(), Some("loop"));
        assert_eq!(state.confirmed_progress.as_ref().unwrap().stop_index, 4);
        assert_eq!(state.matched_stop_timestamps[4], Some(start));
        assert!(state.matched_stop_timestamps[..4].iter().all(Option::is_none));

        let state = manager.get_mut("1840").unwrap();
        state.add_position(33.6495, -117.83000, Some(180.0), start + 1205);
        state.add_position(33.6490, -117.83000, Some(180.0), start + 1210);
        assert!(state.stationary_anchor.is_none());
        perform_global_assignment_at(&mut manager, &gtfs, start + 1210, None);
        let state = manager.get("1840").unwrap();
        assert_eq!(state.assigned_trip_id.as_deref(), Some("loop"));
        assert_eq!(state.confirmed_progress.as_ref().unwrap().stop_index, 5);
        assert_eq!(state.matched_stop_timestamps[4], Some(start));
        assert!(state.matched_stop_timestamps[5].is_some());
    }

    #[test]
    fn cold_start_stationary_does_not_guess_between_directions() {
        let gtfs = loop_trip();
        let start = "2026-12-24T19:22:00Z".parse::<Timestamp>().unwrap().as_second() as u64;
        let mut state = VehicleState::new("1840".into());
        for offset in (0..=60).step_by(5) {
            state.add_position(33.65, -117.83, None, start + offset);
        }
        let mut manager = crate::matcher::VehicleStateManager::mock_with_state(state);
        perform_global_assignment_at(&mut manager, &gtfs, start + 60, None);
        assert!(manager.get("1840").unwrap().assigned_trip_id.is_none());
    }

    #[test]
    fn absent_bus_cannot_reserve_an_active_bus_trip() {
        let gtfs = loop_trip();
        let start = "2026-12-24T19:22:00Z".parse::<Timestamp>().unwrap().as_second() as u64;
        let mut state = seeded_vehicle(start);
        for offset in (5..=30).step_by(5) {
            state.add_position(33.65, -117.83, None, start + offset);
        }
        let mut ghost = state.clone();
        ghost.vehicle_id = "000".into();
        let mut manager = crate::matcher::VehicleStateManager::mock_with_state(state);
        *manager.get_or_create("000") = ghost;
        let active = HashSet::from(["1840".to_string()]);
        perform_global_assignment_at(&mut manager, &gtfs, start + 30, Some(&active));
        assert_eq!(manager.get("1840").unwrap().assigned_trip_id.as_deref(), Some("loop"));
    }

    #[test]
    fn stale_tracking_cannot_reserve_a_trip() {
        let gtfs = loop_trip();
        let start = 1_000;
        let state = seeded_vehicle(start);
        let mut manager = crate::matcher::VehicleStateManager::mock_with_state(state);
        perform_global_assignment_at(&mut manager, &gtfs, start + 121, None);
        let state = manager.get("1840").unwrap();
        assert!(state.assigned_trip_id.is_none());
        assert!(state.confirmed_progress.is_none());
    }

    #[test]
    fn stop_cache_cannot_backfill_replayed_or_nonchronological_matches() {
        let mut state = seeded_vehicle(1_000);
        let mut matches = vec![None; 7];
        matches[0] = Some(1_005);
        matches[4] = Some(1_020);
        matches[5] = Some(990);
        state.merge_matched_stops(&matches);
        assert_eq!(state.matched_stop_timestamps[0], None);
        assert_eq!(state.matched_stop_timestamps[4], Some(1_000));
        assert_eq!(state.matched_stop_timestamps[5], None);
        assert!(!state.add_position(33.65, -117.83, None, 999));
        assert!(!state.add_position(33.65, -117.83, None, 1_000));
    }

    #[test]
    fn test_min_cost_max_flow_global_opt() {
        // Case: V1 prefers T1 (10), T2 (9). V2 only matches T1 (9).
        // Greedy (by max score): V1->T1 (10). V2 unmatched. Total 10. Flow 1.
        // Global: V1->T2 (9), V2->T1 (9). Total 18. Flow 2.

        let mut mcmf = MinCostMaxFlow::new(6);
        // Source 0, Sink 5
        // V1=1, V2=2
        // T1=3, T2=4

        // Source -> Vehicles
        mcmf.add_edge(0, 1, 1, 0);
        mcmf.add_edge(0, 2, 1, 0);

        // Trips -> Sink
        mcmf.add_edge(3, 5, 1, 0);
        mcmf.add_edge(4, 5, 1, 0);

        // Edges
        // V1->T1 (Cost -10)
        mcmf.add_edge(1, 3, 1, -10);
        // V1->T2 (Cost -9)
        mcmf.add_edge(1, 4, 1, -9);
        // V2->T1 (Cost -9)
        mcmf.add_edge(2, 3, 1, -9);

        let (flow, cost) = mcmf.solve(0, 5);

        assert_eq!(flow, 2, "Should assign both vehicles");
        assert_eq!(cost, -18, "Should minimize cost (maximize score) to -18");
    }
}
