#!/usr/bin/env python3
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parent/'ros2_ws'/'src'/'amr_vision'))
from amr_vision.cli import main
if __name__=='__main__':main()
