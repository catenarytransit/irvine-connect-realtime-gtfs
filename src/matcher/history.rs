use crate::matcher::proximity::haversine_distance;
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, VecDeque};
use std::fs::File;
use std::io::{BufReader, BufWriter};

// time cutoff, items older than this will be dropped
const HISTORY_DURATION_SECS: u64 = 60 * 60;
//Memory count, items greater than this size will be dropped
const MAX_POSITION_HISTORY: usize = 3600;
pub const MAX_TELEMETRY_AGE_SECS: u64 = 120;
const STATIONARY_RADIUS_METERS: f64 = 25.0;
const RESUME_RADIUS_METERS: f64 = 35.0;
const STATIONARY_WINDOW_SECS: u64 = 25;
const MIN_STATIONARY_SECS: u64 = 15;
const STATIONARY_SPEED_MPS: f64 = 1.0;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TimestampedPosition {
    pub lat: f64,
    pub lon: f64,
    pub bearing: Option<f32>,
    pub timestamp: u64,
}

/// A physically observed stop occurrence, scoped to the assigned trip and service date.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ConfirmedProgress {
    pub stop_index: usize,
    pub position: TimestampedPosition,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct VehicleState {
    pub vehicle_id: String,
    pub label: Option<String>,
    pub source_id: Option<String>,
    pub position_history: VecDeque<TimestampedPosition>,
    pub visited_stops: Vec<String>,
    pub stop_visit_timestamps: Vec<(String, u64)>,
    pub assigned_trip_id: Option<String>,
    pub route_id: Option<String>,
    pub assigned_start_date: Option<String>,
    pub trip_confidence: f64,
    pub last_stop_visit_time: u64,
    /// Trip ID of the previous trip in the block, for transition detection
    pub previous_trip_id: Option<String>,
    /// Timestamp when we last detected departure from terminus
    pub last_terminus_departure: Option<u64>,
    #[serde(default)]
    pub debug_trip_candidates: Vec<(String, f64)>,
    /// Cached stop timestamps from the winning Viterbi path for the assigned trip.
    /// Trip-update generation consumes this instead of rerunning Viterbi.
    #[serde(default)]
    pub matched_stop_timestamps: Vec<Option<u64>>,
    #[serde(default)]
    pub confirmed_progress: Option<ConfirmedProgress>,
    #[serde(default)]
    pub stationary_anchor: Option<TimestampedPosition>,
}

impl VehicleState {
    pub fn new(vehicle_id: String) -> Self {
        Self {
            vehicle_id,
            label: None,
            source_id: None,
            position_history: VecDeque::with_capacity(MAX_POSITION_HISTORY),
            visited_stops: Vec::new(),
            stop_visit_timestamps: Vec::new(),
            assigned_trip_id: None,
            route_id: None,
            assigned_start_date: None,
            trip_confidence: 0.0,
            last_stop_visit_time: 0,
            previous_trip_id: None,
            last_terminus_departure: None,
            debug_trip_candidates: Vec::new(),
            matched_stop_timestamps: Vec::new(),
            confirmed_progress: None,
            stationary_anchor: None,
        }
    }

    pub fn add_position(
        &mut self,
        lat: f64,
        lon: f64,
        bearing: Option<f32>,
        timestamp: u64,
    ) -> bool {
        if !lat.is_finite() || !lon.is_finite() || lat.abs() > 90.0 || lon.abs() > 180.0 {
            return false;
        }
        if let Some(last) = self.position_history.back() {
            // A repeated or out-of-order vehicle timestamp is not new motion evidence.
            if timestamp <= last.timestamp {
                return false;
            }
            if timestamp - last.timestamp > MAX_TELEMETRY_AGE_SECS {
                self.expire_tracking();
            }
        }

        self.position_history.push_back(TimestampedPosition {
            lat,
            lon,
            bearing,
            timestamp,
        });

        if self.position_history.len() > MAX_POSITION_HISTORY {
            self.position_history.pop_front();
        }

        let cutoff = timestamp.saturating_sub(HISTORY_DURATION_SECS);
        while self
            .position_history
            .front()
            .map(|p| p.timestamp < cutoff)
            .unwrap_or(false)
        {
            self.position_history.pop_front();
        }

        self.update_stationary_anchor();
        true
    }

    pub fn is_fresh(&self, now: u64) -> bool {
        self.position_history.back().is_some_and(|p| {
            p.timestamp <= now.saturating_add(30)
                && now.saturating_sub(p.timestamp) <= MAX_TELEMETRY_AGE_SECS
        })
    }

    pub fn expire_tracking(&mut self) {
        self.clear_for_new_trip();
        self.clear_position_history();
        self.previous_trip_id = None;
        self.last_terminus_departure = None;
    }

    fn update_stationary_anchor(&mut self) {
        let Some(latest) = self.position_history.back() else { return };
        if let Some(anchor) = &self.stationary_anchor {
            if haversine_distance(anchor.lat, anchor.lon, latest.lat, latest.lon)
                <= RESUME_RADIUS_METERS
            {
                return;
            }
            self.stationary_anchor = None;
        }

        let cutoff = latest.timestamp.saturating_sub(STATIONARY_WINDOW_SECS);
        let recent: Vec<_> = self.position_history.iter()
            .filter(|p| p.timestamp >= cutoff)
            .collect();
        let Some(first) = recent.first() else { return };
        if recent.len() < 3 || latest.timestamp - first.timestamp < MIN_STATIONARY_SECS {
            return;
        }
        if recent.iter().any(|p| {
            haversine_distance(first.lat, first.lon, p.lat, p.lon) > STATIONARY_RADIUS_METERS
        }) {
            return;
        }
        let mut speeds: Vec<_> = recent.windows(2).map(|pair| {
            haversine_distance(pair[0].lat, pair[0].lon, pair[1].lat, pair[1].lon)
                / (pair[1].timestamp - pair[0].timestamp) as f64
        }).collect();
        speeds.sort_by(f64::total_cmp);
        if speeds[speeds.len() / 2] <= STATIONARY_SPEED_MPS {
            self.stationary_anchor = Some((**first).clone());
        }
    }

    pub fn record_stop_visit(&mut self, stop_id: &str, timestamp: u64) {
        if self
            .visited_stops
            .last()
            .map(|s| s != stop_id)
            .unwrap_or(true)
        {
            self.visited_stops.push(stop_id.to_string());
            self.stop_visit_timestamps
                .push((stop_id.to_string(), timestamp));
            self.last_stop_visit_time = timestamp;
        }
    }

    pub fn clear_for_new_trip(&mut self) {
        self.visited_stops.clear();
        self.stop_visit_timestamps.clear();
        self.assigned_trip_id = None;
        self.assigned_start_date = None;
        self.route_id = None;
        self.trip_confidence = 0.0;
        self.matched_stop_timestamps.clear();
        self.confirmed_progress = None;
    }

    /// Called when we detect the vehicle has departed terminus on a new trip.
    /// Preserves position history but marks the transition point.
    pub fn transition_to_new_trip(&mut self, new_trip_id: &str, departure_timestamp: u64) {
        self.previous_trip_id = self.assigned_trip_id.take();
        self.assigned_trip_id = Some(new_trip_id.to_string());
        self.last_terminus_departure = Some(departure_timestamp);
        self.visited_stops.clear();
        self.stop_visit_timestamps.clear();
        self.matched_stop_timestamps.clear();
        self.confirmed_progress = None;
        self.stationary_anchor = None;
        // route_id will be updated by the next assignment loop if needed,
        // but ideally we should set it here if we knew it.
        // For now, the global assignment loop will handle setting route_id.
    }

    pub fn replace_matched_stops(&mut self, matched_stops: &[Option<u64>]) {
        self.matched_stop_timestamps.clear();
        self.matched_stop_timestamps
            .extend_from_slice(matched_stops);
    }

    pub fn merge_matched_stops(&mut self, matched_stops: &[Option<u64>]) {
        if self.matched_stop_timestamps.len() != matched_stops.len() {
            self.replace_matched_stops(matched_stops);
            return;
        }

        // Never backfill a previously skipped stop using a later GPS observation.
        // An accepted arrival is immutable, and new arrivals must be chronological.
        let mut last = self.matched_stop_timestamps.iter().rposition(Option::is_some);
        let mut last_ts = last.and_then(|idx| self.matched_stop_timestamps[idx]).unwrap_or(0);
        for (idx, new_match) in matched_stops.iter().enumerate() {
            if last.is_some_and(|previous| idx <= previous) {
                continue;
            }
            if let Some(ts) = *new_match {
                if ts >= last_ts {
                    self.matched_stop_timestamps[idx] = Some(ts);
                    last = Some(idx);
                    last_ts = ts;
                }
            }
        }
    }

    /// Clear position history entirely (use when transitioning between blocks or long gaps)
    pub fn clear_position_history(&mut self) {
        self.position_history.clear();
        self.stationary_anchor = None;
    }
}

#[derive(Debug, Default, Serialize, Deserialize)]
pub struct VehicleStateManager {
    states: HashMap<String, VehicleState>,
}

impl VehicleStateManager {
    pub fn new() -> Self {
        Self {
            states: HashMap::new(),
        }
    }

    pub fn load(path: &str) -> std::io::Result<Self> {
        let file = File::open(path)?;
        let reader = BufReader::new(file);
        let states = serde_json::from_reader(reader)?;
        Ok(states)
    }

    pub fn save(&self, path: &str) -> std::io::Result<()> {
        let file = File::create(path)?;
        let writer = BufWriter::new(file);
        serde_json::to_writer(writer, self)?;
        Ok(())
    }

    pub fn get_or_create(&mut self, vehicle_id: &str) -> &mut VehicleState {
        self.states
            .entry(vehicle_id.to_string())
            .or_insert_with(|| VehicleState::new(vehicle_id.to_string()))
    }

    pub fn get(&self, vehicle_id: &str) -> Option<&VehicleState> {
        self.states.get(vehicle_id)
    }

    pub fn get_mut(&mut self, vehicle_id: &str) -> Option<&mut VehicleState> {
        self.states.get_mut(vehicle_id)
    }

    pub fn all_states(&self) -> impl Iterator<Item = &VehicleState> {
        self.states.values()
    }

    #[cfg(test)]
    pub fn mock_with_state(state: VehicleState) -> Self {
        let mut states = HashMap::new();
        states.insert(state.vehicle_id.clone(), state);
        Self { states }
    }
}
