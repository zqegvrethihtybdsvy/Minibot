"""Export a recorded table map, including detected beacons and robot X/Y."""
import argparse
from pathlib import Path
from minibot_mission.mapping import export_gif

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("json", type=Path)
    parser.add_argument("--gif", type=Path, help="output filename (default: alongside JSON)")
    parser.add_argument("--show-coordinates", action="store_true")
    args = parser.parse_args()
    target = args.gif or args.json.with_suffix(".gif")
    export_gif(args.json, target, coordinates=args.show_coordinates)
    print(target)
