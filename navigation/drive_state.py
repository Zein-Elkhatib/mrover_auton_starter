import numpy as np

from context import Context
from context import Rover
from drive import get_drive_command
from state_machine.state import State
from tag_seek import TagSeekState


class DriveState(State):
    def on_enter(self, context) -> None:
        pass

    def on_exit(self, context) -> None:
        pass

    def on_loop(self, context) -> State:
        target = np.array([7.0, -2.0, 0.0])
        
        # Get the rover's current pose. If we don't have a valid pose  from the system yet, stay in this DriveState and try again next loop.
        rover_pose = context.rover.get_pose()
        if rover_pose is None:
            return self
        #  Use get_drive_command() to evaluate our route. You need to extract two things from this function: the drive command itself, and our completion status.
        # (HINT: Use tshresholds 0.7 and 0.2 for completion_thresh and turn_in_place_thresh respectively.)
        drive_cmd, is_completed = get_drive_command(
            target, rover_pose, completion_thresh=.7, turn_in_place_thresh =.2
        )
        # : If we are finished getting to the target, transition to the TagSeekState.
        if is_completed:
            return TagSeekState()
        # : Send the drive command to the rover
        context.rover.send_drive_command(drive_cmd)
        # : Tell state machine to stay in the DriveState (keep driving) by returning self
        return self