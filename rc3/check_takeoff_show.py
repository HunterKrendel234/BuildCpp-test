"""One complete Show CSV, using the same installed client as check_show_ros.py."""
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import threading
import time
from unittest.mock import patch


CSV = b"""show
delay,0.6
0,0,0,0.10,0,0,0,0
delay,5.0
1,0,0,0.625,0,0,0,0
delay,1.2
2,0.25,0,0.625,0,0,0,0
3,0.50,-0.25,0.625,0,0,0,0
"""


def play(rig):
    from clover_show.client import CloverShowNode
    from clover_show.protocol import StreamDecoder, create_action_message, create_message
    from rclpy.executors import SingleThreadedExecutor
    from height_fixture import isolated

    isolated()
    with TemporaryDirectory() as directory:
        config = Path(directory) / "client.ini"
        config.write_text("id = takeoff_fixture\n[FLIGHT]\nframe_id = map\n[LED]\nuse = false\n"
                          "[BROADCAST]\nuse = false\n[TELEMETRY]\ntransmit = false\n", encoding="utf-8")
        with patch.object(CloverShowNode, "_git_version", return_value="isolated"):
            show = CloverShowNode(str(config))
        executor = SingleThreadedExecutor()
        executor.add_node(show)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()
        decoder = StreamDecoder()

        def deliver(packet):
            # Exercise the actual framing and message handler, no socket workers.
            assert not decoder.feed(packet[:1])
            [(header, payload)] = decoder.feed(packet[1:])
            show.network._process_message(header, payload)

        try:
            keys = ("get_telemetry", "height_ready", "set_position", "land")
            rig.wait(lambda: show.connected_state() and all(
                show.control.clients[key].service_is_ready() for key in keys), "Show discovery")
            deliver(create_message(CSV, "binary", "message", {"action": "filetransfer", "filepath": "animation.csv"}))
            assert show.animation.state == "OK", show.animation.state
            deliver(create_action_message("start", kwargs={"time": time.time() + .3}))
            runner = show.runner
            assert runner._thread, runner.last_task
            rig.wait(lambda: not runner._thread.is_alive(), "CSV did not finish", 18.)
            assert not runner.cancelled and runner.last_task == "No task", runner.last_task
            assert not rig.state.armed and rig.landed_from, rig.row
            assert math.dist(rig.landed_from[:2], (.5, -.25)) < .01, rig.landed_from
            assert abs(rig.landed_from[2] - .525) <= .05, rig.landed_from
            assert max(row.rise for row in rig.plant.rows) < .65
            # The first frame holds the initial local .10 m while arming.
            # Require physical rest until the first observed climb target.
            climb = next(ms for ms, target in zip(rig.target_times, rig.targets)
                         if target.active and target.position_in_map.z > .30)
            assert climb > rig.start.ms
            assert max(r.rise for r in rig.plant.rows if r.ms < climb) < .005
            # Validate the emitted horizontal commands in order. Never drive
            # simulated motion directly from CSV frames or NavTarget.
            points = []
            for _, _, xy, _, _ in rig.outputs:
                if xy is not None and (not points or math.dist(points[-1], xy) > 1e-5):
                    points.append(xy)
            assert points == [(0., 0.), (.25, 0.), (.5, -.25)], points
            assert any(rise > .4 and xy == (.25, 0.) for _, rise, xy, _, _ in rig.outputs)
            print("Running Show complete, ordered XY outputs", points, "landing", rig.landed_from, flush=True)
        finally:
            show.runner.stop(close=True)
            show.control.stopping.set()
            show.runner.stop(wait=True)
            executor.shutdown()
            thread.join()
            show.destroy_node()
