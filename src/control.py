"""Command-line loader and controls: python3 src/control.py --help."""
import argparse
import json
from pathlib import Path

from client import Connection, load_robot


def main():
    # Parse command-line arguments and execute the corresponding control command for the robot or simulation environment.
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=9095)
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("robot").add_argument("file")
    sub.add_parser("choreography").add_argument("file")
    sub.add_parser("joints")
    sub.add_parser("pause")
    sub.add_parser("resume")
    sub.add_parser("reset")
    sub.add_parser("fire").add_argument("transition")
    save = sub.add_parser("save")
    save.add_argument("identifier")
    save.add_argument("file")
    sub.add_parser("load").add_argument("identifier")
    sub.add_parser("list")
    pose = sub.add_parser("pose")
    pose.add_argument("positions", nargs="+", help="joint=value, angles in radians, distances in metres")
    args = parser.parse_args()
    try:
        with Connection(args.port) as connection:
            command = args.command

            # Load the robot description into the parameter server, which is used by the robot_state_publisher node. Robot description is in URDF format, which is an XML format used by ROS. 
            # The robot_state_publisher node will then publish the joint positions to the /joint_states topic, which is used by the joint_state_publisher node.
            if command == "robot":
                result = load_robot(connection, Path(args.file).read_text(encoding="utf-8"))

            # Publish the new joint positions to the /joint_trajectory topic, which is used by the joint_state_publisher node.
            elif command == "pose":
                pairs = [pair.split("=", 1) for pair in args.positions]
                connection.send({
                    "op": "publish", 
                    "topic": "/joint_trajectory", 
                    "msg": {
                        "joint_names": [p[0] for p in pairs], 
                        "points": [{"positions": [float(p[1]) for p in pairs]}]
                    }
                })
                result = {"sent": True}

            else:
                # Viewer buttons 
                services = {
                    "joints": ("/viewer/model", {}), 
                    "pause": ("/fsm/set_running", {"data": False}),
                    "resume": ("/fsm/set_running", {"data": True}), 
                    "reset": ("/joint_state_publisher/reset", {}),
                    "list": ("/fsm/list_saved", {})}

                # Load choreography, save/load FSM state, or fire a transition in the FSM.
                if command == "choreography":
                    services[command] = ("/fsm/update_logic", json.loads(Path(args.file).read_text()))
                elif command == "save":
                    document = json.loads(Path(args.file).read_text())
                    document["identifier"] = args.identifier
                    services[command] = ("/fsm/save_to_file", document)
                elif command == "load":
                    services[command] = ("/fsm/load_from_file", {"identifier": args.identifier})
                elif command == "fire":
                    services[command] = ("/fsm/fire_transition", {"transition": args.transition})

                # Call selected service
                result = connection.call(*services[command])

                if not result["result"]:
                    raise ValueError(result["status"])
                if command == "load":
                    result = connection.call("/fsm/update_logic", result["values"])
                    if not result["result"]:
                        raise ValueError(result["status"])
            print(json.dumps(result, indent=2))
    except (OSError, ValueError, TimeoutError) as error:
        parser.exit(1, str(error)+"\n")


if __name__ == "__main__":
    main()
