#!/usr/bin/env python3
"""Drive a path to completion with bline.FollowPath.

A plain script rather than a `wpilib.TimedRobot`, for the same reason
build_and_draw.py is one: it runs anywhere `bline` is installed, with no HAL and
no simulator, so it is something you can actually execute after an install.

The "drivetrain" below is a perfect integrator -- whatever speeds the command
asks for, the robot achieves exactly, instantly. That is not a simulation of a
real robot, and it is not meant to be; it is the smallest thing that closes the
loop so you can watch the command's traversal, handoffs and event triggers
happen in order.

    python examples/follow_path.py
"""

import math

from wpimath import ChassisVelocities, PIDController, Pose2d, Rotation2d

import bline
from bline import FollowPath

LOOP_PERIOD = 0.02


class PerfectDrivetrain:
    """Achieves the commanded speeds exactly, and integrates them into a pose."""

    def __init__(self, start: Pose2d) -> None:
        self.pose = start
        self.speeds = ChassisVelocities()

    def get_pose(self) -> Pose2d:
        return self.pose

    def get_robot_relative_speeds(self) -> ChassisVelocities:
        return self.speeds

    def drive_robot_relative(self, speeds: ChassisVelocities) -> None:
        self.speeds = speeds
        # The command hands back robot-relative speeds, which is what a real
        # drivetrain wants; integrating them needs the field-relative form.
        field = speeds.to_field_relative(self.pose.rotation())
        self.pose = Pose2d(
            self.pose.x + field.vx * LOOP_PERIOD,
            self.pose.y + field.vy * LOOP_PERIOD,
            Rotation2d(self.pose.rotation().radians() + field.omega * LOOP_PERIOD),
        )


def main() -> None:
    bline.Path.set_default_global_constraints(
        bline.DefaultGlobalConstraints(
            max_velocity_meters_per_sec=4.5,
            max_acceleration_meters_per_sec2=7.0,
            max_velocity_deg_per_sec=720.0,
            max_acceleration_deg_per_sec2=1500.0,
            end_translation_tolerance_meters=0.03,
            end_rotation_tolerance_deg=2.0,
            intermediate_handoff_radius_meters=0.2,
        )
    )

    path = bline.Path(
        [
            bline.Waypoint(Pose2d(1.4, 5.5, Rotation2d.from_degrees(0.0))),
            bline.TranslationTarget(3.2, 5.5, 0.3),
            bline.EventTrigger(0.6, "raise-elevator"),
            bline.Waypoint(Pose2d(5.0, 4.0, Rotation2d.from_degrees(90.0))),
        ]
    )

    # Event trigger actions are registered once, by the lib_key the path element
    # carries. A callable runs inline from execute(), so it must be quick; pass a
    # commands2.Command instead and BLine schedules it.
    fired = []
    FollowPath.register_event_trigger(
        "raise-elevator", lambda: fired.append("raise-elevator")
    )

    drive = PerfectDrivetrain(path.get_start_pose())

    # A deterministic clock, so a script that is not running at 50 Hz still
    # produces the dt the controllers are tuned for.
    elapsed = [0.0]
    FollowPath.set_timestamp_supplier(lambda: elapsed[0])

    builder = FollowPath.Builder(
        None,  # a real robot passes its drive subsystem here, to be required
        drive.get_pose,
        drive.get_robot_relative_speeds,
        drive.drive_robot_relative,
        PIDController(5.0, 0.0, 0.0),  # translation
        PIDController(3.0, 0.0, 0.0),  # rotation
        PIDController(2.0, 0.0, 0.0),  # cross-track
    )

    command = builder.build(path)
    command.initialize()

    print(f"{'t':>6}  {'x':>6} {'y':>6} {'deg':>7}   "
          f"{'remaining':>9}  {'tgt':>3} {'rot':>3}")
    tick = 0
    while not command.is_finished() and tick < 500:
        elapsed[0] += LOOP_PERIOD
        command.execute()
        tick += 1

        if tick % 25 == 0 or command.is_finished():
            print(
                f"{elapsed[0]:6.2f}  {drive.pose.x:6.2f} {drive.pose.y:6.2f} "
                f"{math.degrees(drive.pose.rotation().radians()):7.1f}   "
                f"{command.get_remaining_path_distance_meters():9.3f}  "
                f"{command.get_current_translation_element_index():3d} "
                f"{command.get_current_rotation_element_index():3d}"
            )

    command.end(False)

    print(f"\nfinished after {tick} ticks ({elapsed[0]:.2f} s)")
    print(f"events fired: {fired}")
    print(
        f"ended at ({drive.pose.x:.3f}, {drive.pose.y:.3f}) facing "
        f"{math.degrees(drive.pose.rotation().radians()):.1f} deg"
    )

    FollowPath.set_timestamp_supplier(None)
    FollowPath.clear_event_triggers()


if __name__ == "__main__":
    main()
