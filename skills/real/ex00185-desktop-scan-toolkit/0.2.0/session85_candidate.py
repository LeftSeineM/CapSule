from x2robot.sdk import RobotModeParam,RobotWorkMode,ManipulatorControlMode,ManipulatorControlModeParam
def enable_session(robot,check):
 check()
 ack=robot.system.set_work_mode(RobotModeParam(mode=RobotWorkMode.SDK),timeout=4)
 if ack.is_success is not True:raise RuntimeError('work mode refused')
 check()
 joint=ManipulatorControlMode.MANIPULATOR_JOINT_POSITIONS
 ack=robot.robot_control.set_manipulator_control_mode(ManipulatorControlModeParam(mode=joint),timeout=4)
 if ack.is_success is not True:raise RuntimeError('joint mode refused')
 check()
 if robot.robot_control.get_manipulator_control_mode(timeout=1).mode!=joint:raise RuntimeError('mode mismatch')
 check()
