use crate::gtfs::{GtfsData, Stop, StopTime, Trip};
use gtfs_structures::{GtfsReader, RawGtfs};
use std::collections::HashMap;
use std::io::{Cursor, Error, ErrorKind};

const GTFS_URL: &str = "https://github.com/catenarytransit/irvine-connect-schedule-gtfs/releases/download/latest/gtfs.zip";

type LoadError = Box<dyn std::error::Error + Send + Sync>;

pub async fn load_gtfs() -> Result<GtfsData, LoadError> {
    println!("Downloading GTFS from {}", GTFS_URL);

    let response = reqwest::get(GTFS_URL).await?.error_for_status()?;
    let bytes = response.bytes().await?;

    println!("Downloaded {} bytes, extracting...", bytes.len());

    parse_gtfs(bytes.as_ref())
}

fn parse_gtfs(bytes: &[u8]) -> Result<GtfsData, LoadError> {
    // Use the raw reader to preserve trips.txt row order, which is used by
    // the matcher's existing indices and tie-breaking. Parse by GTFS column
    // names, not by the old generator's CSV field positions.
    let raw = GtfsReader::default()
        .read_shapes(false)
        .raw()
        .read_from_reader(Cursor::new(bytes))?;
    convert_gtfs(raw)
}

fn invalid_data(message: String) -> Error {
    Error::new(ErrorKind::InvalidData, message)
}

fn convert_gtfs(raw: RawGtfs) -> Result<GtfsData, LoadError> {
    let mut stops = HashMap::new();
    for stop in raw.stops? {
        let id = stop.id;
        let lat = stop.latitude.ok_or_else(|| invalid_data(format!("missing latitude for stop {id}")))?;
        let lon = stop.longitude.ok_or_else(|| invalid_data(format!("missing longitude for stop {id}")))?;
        if !lat.is_finite() || !lon.is_finite() || !(-90.0..=90.0).contains(&lat) || !(-180.0..=180.0).contains(&lon) {
            return Err(invalid_data(format!("invalid coordinates for stop {id}")).into());
        }
        let name = stop.name.unwrap_or_default();
        stops.insert(id.clone(), Stop { id, name, lat, lon });
    }

    let mut stop_times_map: HashMap<String, Vec<StopTime>> = HashMap::new();
    for st in raw.stop_times? {
        if !stops.contains_key(&st.stop_id) {
            return Err(invalid_data(format!("unknown stop {} in trip {}", st.stop_id, st.trip_id)).into());
        }
        stop_times_map.entry(st.trip_id).or_default().push(StopTime {
            stop_id: st.stop_id,
            sequence: st.stop_sequence,
            arrival_time: format_time(st.arrival_time),
            arrival_time_secs: st.arrival_time,
            departure_time: format_time(st.departure_time),
            departure_time_secs: st.departure_time,
        });
    }
    for times in stop_times_map.values_mut() {
        times.sort_by_key(|st| st.sequence);
    }

    let mut trips: Vec<Trip> = Vec::new();
    let mut trips_by_block: HashMap<String, Vec<usize>> = HashMap::new();
    let mut weekday_trips: Vec<usize> = Vec::new();
    let mut weekend_trips: Vec<usize> = Vec::new();

    for trip in raw.trips? {
        let stop_times = stop_times_map.remove(&trip.id).unwrap_or_default();
        if stop_times.is_empty() {
            return Err(invalid_data(format!("no stop times for trip {}", trip.id)).into());
        }
        let block_id = trip.block_id.unwrap_or_default();
        let idx = trips.len();
        if trip.service_id == "Weekday" {
            weekday_trips.push(idx);
        } else {
            weekend_trips.push(idx);
        }

        trips_by_block.entry(block_id.clone()).or_default().push(idx);
        trips.push(Trip::new(
            trip.id, trip.route_id, trip.service_id, block_id, stop_times, &stops,
        ));
    }

    if let Some(id) = stop_times_map.keys().next() {
        return Err(invalid_data(format!("stop times reference unknown trip {id}")).into());
    }
    for indices in trips_by_block.values_mut() {
        indices.sort_by_key(|&i| trips[i].start_time_minutes().unwrap_or(0));
    }

    Ok(GtfsData::new(
        stops,
        trips,
        trips_by_block,
        weekday_trips,
        weekend_trips,
    ))
}

// GTFS uses elapsed seconds within the service day; hours can exceed 23.
fn format_time(seconds: Option<u32>) -> String {
    seconds.map(|s| format!("{:02}:{:02}:{:02}", s / 3600, (s / 60) % 60, s % 60))
        .unwrap_or_default()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Write;
    use zip::write::SimpleFileOptions;

    fn fixture(reordered: bool) -> Vec<u8> {
        let (stops, trips, stop_times) = if reordered {
            (
                "stop_id,stop_code,stop_name,stop_desc,stop_lon,stop_lat,zone_id\ns1,,First,,-117.7,33.6,\ns2,,Second,,-117.8,33.7,\n",
                "trip_id,service_id,route_id,shape_id,trip_headsign,block_id\nt1,Weekday,5956,63618,,0520\nt2,Weekday,5956,63618,,0520\nt3,Weekend,5956,63618,,0720\n",
                "trip_id,stop_id,stop_sequence,arrival_time,departure_time,timepoint,stop_headsign\nt1,s2,2,24:10:00,24:11:00,1,\nt1,s1,1,23:50:00,23:51:00,1,\nt2,s1,1,25:00:00,25:00:00,1,\nt3,s2,1,08:00:00,08:00:00,1,\n",
            )
        } else {
            (
                "stop_id,stop_code,stop_name,stop_lat,stop_lon\ns1,,First,33.6,-117.7\ns2,,Second,33.7,-117.8\n",
                "route_id,service_id,trip_id,shape_id,block_id\n5956,Weekday,t1,63618,0520\n5956,Weekday,t2,63618,0520\n5956,Weekend,t3,63618,0720\n",
                "trip_id,arrival_time,departure_time,stop_id,stop_sequence,stop_headsign,timepoint\nt1,24:10:00,24:11:00,s2,2,,1\nt1,23:50:00,23:51:00,s1,1,,1\nt2,25:00:00,25:00:00,s1,1,,1\nt3,08:00:00,08:00:00,s2,1,,1\n",
            )
        };
        let mut zip = zip::ZipWriter::new(Cursor::new(Vec::new()));
        for (name, data) in [
            ("stops.txt", stops),
            ("trips.txt", trips),
            ("stop_times.txt", stop_times),
            ("agency.txt", "agency_id,agency_name,agency_url,agency_timezone\nIC,Irvine Connect,https://www.cityofirvine.org/irvine-connect,America/Los_Angeles\n"),
            ("routes.txt", "route_id,agency_id,route_short_name,route_long_name,route_type\n5956,IC,IC,Irvine Connect,3\n"),
        ] {
            zip.start_file(name, SimpleFileOptions::default().compression_method(zip::CompressionMethod::Stored)).unwrap();
            zip.write_all(data.as_bytes()).unwrap();
        }
        zip.finish().unwrap().into_inner()
    }

    #[test]
    fn old_and_reordered_schedule_columns_preserve_matching_data() {
        for reordered in [false, true] {
            let gtfs = parse_gtfs(&fixture(reordered)).unwrap();
            assert_eq!(gtfs.trips.len(), 3);
            assert_eq!(gtfs.stops["s1"].lat, 33.6);
            assert_eq!(gtfs.stops["s1"].lon, -117.7);
            assert_eq!(gtfs.weekday_trips, vec![0, 1]);
            assert_eq!(gtfs.weekend_trips, vec![2]);
            let trip = gtfs.get_trip_by_id("t1").unwrap();
            assert_eq!(trip.route_id, "5956");
            assert_eq!(trip.block_id, "0520");
            assert_eq!(trip.stop_times[0].stop_id, "s1");
            assert_eq!(trip.stop_times[1].stop_id, "s2");
            assert_eq!(trip.stop_times[1].arrival_time_secs, Some(87000));
            assert_eq!(trip.stop_times[1].departure_time_secs, Some(87060));
            assert_eq!(trip.stop_times[1].arrival_time, "24:10:00");
            assert_eq!(gtfs.get_next_trip_in_block("t1").unwrap().trip_id, "t2");
            assert_eq!(gtfs.get_previous_trip_in_block("t2").unwrap().trip_id, "t1");
            assert!(trip.cumulative_distances[1] > 0.0);
        }
    }

    #[test]
    fn service_day_time_format_does_not_wrap() {
        assert_eq!(format_time(None), "");
        assert_eq!(format_time(Some(0)), "00:00:00");
        assert_eq!(format_time(Some(90_061)), "25:01:01");
    }
}
