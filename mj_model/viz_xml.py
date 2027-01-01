import mujoco.viewer
import sys

def main(path):
    mujoco.viewer.launch_from_path(path)

main(sys.argv[1])