"""Foreground Project 3 runtime. No robot or motion producers start here."""
import argparse
import errno
from pathlib import Path
import threading
import time

from gateway import Gateway
from nodes import ParameterServer, RobotStatePublisher, RobotWorldStatePublisher
from choreography import JointStatePublisher, FiniteStateMachine


def main():
    # Parse command-line arguments and start the runtime with optional demo mode, which includes the joint servo and finite state machine (FSM) for choreography.
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=9095, help="TCP port (default: 9095)")
    parser.add_argument("--demo", action="store_true", help="start the joint servo and FSM")
    parser.add_argument("--fsm-dir", type=Path, default=Path(__file__).resolve().parents[1]/"fsm", help="saved choreography directory")
    args = parser.parse_args()
    bus = Gateway()
    ParameterServer(bus)
    state = RobotStatePublisher(bus)
    world = RobotWorldStatePublisher(bus, state)
    servo = JointStatePublisher(bus) if args.demo else None
    fsm = FiniteStateMachine(bus, args.fsm_dir) if args.demo else None

    def viewer_model(args):
        robot = state.robot
        if robot is None:
            return {}, False, "no robot loaded"
        return {"version": state.loaded_version, "root": robot.root, "links": robot.links,
                "visuals": robot.visuals, "joints": [{"name": j.name, "kind": j.kind,
                "parent": j.parent, "child": j.child,
                "lower": None if j.kind in ("continuous", "fixed") else j.lower,
                "upper": None if j.kind in ("continuous", "fixed") else j.upper}
                for j in robot.joints]}, True, ""
    bus.local_services["/viewer/model"] = viewer_model
    stop = threading.Event()

    # Update loop for the joint servo, FSM, and state publishers. 
    # Runs in a separate thread and ticks the servo and FSM if demo mode is enabled, as well as ticking the state and world publishers. 
    def update():
        previous = time.monotonic()
        while not stop.is_set():
            start = time.monotonic()
            # Model replacement, status publication, and both transform
            # publications are atomic with respect to external service calls.
            with bus.lock:
                if servo:
                    servo.tick(min(start-previous, .25))
                    fsm.tick()
                state.tick()
                world.tick()
                bus.expire_calls()
            previous = start
            stop.wait(max(0.0, 0.1 - (time.monotonic() - start)))

    # Start the update loop in a separate thread.
    worker = threading.Thread(target=update, daemon=True)
    worker.start()
    try:
        # Start the TCP server to listen for incoming connections on the specified port.
        bus.serve(port=args.port)

        
    except KeyboardInterrupt:
        pass
    except OSError as error:
        if error.errno == errno.EADDRINUSE:
            parser.exit(1, "Port %d is already in use. Stop the existing runtime with Ctrl+C "
                        "in its terminal, then try again.\n"
                        "To identify it: lsof -nP -iTCP:%d -sTCP:LISTEN\n"
                        "Or use another port: python3 src/main.py --demo --port 9195\n"
                        % (args.port, args.port))
        raise
    finally:
        stop.set()
        worker.join(timeout=2)


if __name__ == "__main__":
    main()
