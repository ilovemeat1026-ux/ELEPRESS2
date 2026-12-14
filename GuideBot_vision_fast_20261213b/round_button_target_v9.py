"""Round-button vision v9 (new file; v8 and older untouched).

v8 acquisition/tracking logic is reused unchanged; v9 is the module name paired
with wall_target_v9, which auto-acquires the button reference from the live
frame so no manual freeze/selection/calibration is required.
"""
from round_button_target_v8 import candidates, RoundButtonTracker
