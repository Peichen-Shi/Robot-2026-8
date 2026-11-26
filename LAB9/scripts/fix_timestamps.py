"""Convert the packaged ORB-SLAM3 and Kimera outputs to TUM trajectories."""

import argparse
from pathlib import Path

from evo.tools import file_interface


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, default=Path(__file__).resolve().parents[1] / "data")
    args = parser.parse_args()
    orb = args.data / "orbslam"
    kimera = args.data / "kimera"

    orb_traj = file_interface.read_tum_trajectory_file(str(orb / "CameraTrajectory.txt"))
    orb_traj.timestamps = orb_traj.timestamps / 1e9
    file_interface.write_tum_trajectory_file(str(orb / "orb_slam3.txt"), orb_traj)

    kimera_traj = file_interface.read_euroc_csv_trajectory(str(kimera / "traj_vio.csv"))
    file_interface.write_tum_trajectory_file(str(kimera / "kimera.txt"), kimera_traj)


if __name__ == "__main__":
    main()
