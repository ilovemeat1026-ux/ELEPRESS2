"""New vision-service entry (old panel_web.py and old vision modules untouched).
Aliases wall_target/round_button_target/wall_tracking to the v2 modules before
loading panel_web and running its main().
"""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import round_button_target_v2
import wall_tracking_v2
import wall_target_v2

sys.modules['round_button_target'] = round_button_target_v2
sys.modules['wall_tracking'] = wall_tracking_v2
sys.modules['wall_target'] = wall_target_v2

import panel_web

if __name__ == '__main__':
    panel_web.main()
