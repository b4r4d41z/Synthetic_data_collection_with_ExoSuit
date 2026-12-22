"""Read-only audit of one episode with the Jazzy workspace sourced."""
import argparse
from collections import Counter, defaultdict
from fractions import Fraction
import json
from pathlib import Path

from isaac_eff_control.observation_sync import SECOND, TOPIC, DIAGNOSTICS, validate_snapshot


def audit(directory):
    import rosbag2_py
    from dynamic_biped.msg import ObservationSnapshot
    from rclpy.serialization import deserialize_message
    from std_msgs.msg import String
    from rosgraph_msgs.msg import Clock
    from isaac_eff_control.recording_readiness import stamp_ns

    metadata = json.loads((directory/'episode.json').read_text())
    episode = metadata['bfm']['episode']
    sync = episode.get('observation_sync')
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(directory/'bag'), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    counts = Counter()
    arrivals = defaultdict(list)
    rows, clocks, latencies = {}, [], []
    while reader.has_next():
        topic, payload, receipt = reader.read_next()
        counts[topic] += 1
        arrivals[topic].append(receipt)
        if topic == '/clock':
            clocks.append(stamp_ns(deserialize_message(payload, Clock).clock))
        if topic == DIAGNOSTICS:
            stats = json.loads(deserialize_message(payload, String).data)
            if (not sync or stats['episode_id'] != episode['episode_id']
                    or stats['simulation_session_id'] != sync['simulation_session_id']):
                raise ValueError('foreign diagnostics')
        if topic != TOPIC:
            continue
        if not sync:
            raise ValueError('observation in legacy episode')
        msg = deserialize_message(payload, ObservationSnapshot)
        identity = validate_snapshot(msg, episode['episode_id'], sync['simulation_session_id'])
        if msg.step_id in rows:
            raise ValueError('duplicate observation')
        ref = Fraction(int(msg.reference_numerators[0]), int(msg.reference_denominators[0]))
        rows[msg.step_id] = (*identity, ref)
        latencies.append(msg.observation_assembly_latency_ns)

    if len(clocks) < 2 or max(clocks) == min(clocks):
        raise ValueError('insufficient clock evidence')
    wall = max(arrivals['/clock']) - min(arrivals['/clock'])
    report = dict(counts=counts, clock_rtf=(max(clocks)-min(clocks))/wall if wall else None)
    # Receipt gaps include transport and scheduling. They are responsiveness proxies only.
    report['max_receipt_gap_ms'] = {
        t: max(b-a for a, b in zip(times, times[1:]))/1e6
        for t, times in arrivals.items() if len(times) > 1}
    if sync:
        if len(rows) < 2 or not counts[DIAGNOSTICS]:
            raise ValueError('incomplete synchronized recording')
        ordered = sorted(rows.values())
        for a, b in zip(ordered, ordered[1:]):
            if any(x >= y for x, y in zip(a, b)):
                raise ValueError('non-increasing step, time or Fabric reference')
        report.update(interior_step_gaps=max(rows)-min(rows)+1-len(rows),
                      observation_hz=(len(rows)-1)*SECOND/(ordered[-1][2]-ordered[0][2]),
                      assembly_p95_ms=sorted(latencies)[int(.95*(len(rows)-1))]/1e6)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('episode_directory', type=Path)
    print(json.dumps(audit(parser.parse_args().episode_directory), indent=2, sort_keys=True))
