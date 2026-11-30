"""Protocol-level lift and QR checks, independent of ROS."""
import math
import os
import re

# 本车树莓派代码（prepare_online.sh、BlueRoute、terminal_remote.py、HANDOFF）一致：
# 20° = 抬升（顶起货架），160° = 下降（空载下位）。如现场遥控实测相反，用环境变量覆盖。
LIFT_UP = int(os.environ.get('JAR_V2_LIFT_UP', '20'))
LIFT_DOWN = int(os.environ.get('JAR_V2_LIFT_DOWN', '160'))


def lift_settled(sample,lifter_state,angle,sent,now):
    """Fallback for the current V8 bridge, which has no lift command sequence.

    The bridge publishes /lifter_state=<angle> only after the firmware acknowledged
    the commanded angle and the servo reports it as settled.
    """
    value,received=lifter_state
    return (value==angle and received>sent+.3 and now-received<=.5
            and sample.get('lift_state') in (1,3,5) and sample.get('drive_ready')
            and not sample.get('inhibited') and not sample.get('lift_fault')
            and not sample.get('motor_fault') and not sample.get('motor_fault_latched')
            and abs(sample.get('angle',math.inf)-angle)<=3)


def lift_complete(sample,session,sequence,angle):
    return (sample.get('lift_session_id')==session
            and sample.get('lift_command_seq')==sequence
            and sample.get('lift_completed_seq')==sequence
            and sample.get('lift_pending') is False and sample.get('drive_ready')
            and not sample.get('inhibited') and not sample.get('lift_fault')
            and not sample.get('motor_fault') and not sample.get('motor_fault_latched')
            and abs(sample.get('angle',math.inf)-angle)<=3)


def qr_matches(code,expected):
    if expected.endswith('_'):
        return re.fullmatch(re.escape(expected)+r'[A-Za-z0-9]{4}',code) is not None
    return code==expected


def localization_covariance_ok(covariance):
    """Accept numerical roundoff near zero, never materially negative variance."""
    if len(covariance)<36:return False
    for index,limit in ((0,.03),(7,.03),(35,.08)):
        value=covariance[index]
        if not math.isfinite(value) or value < -1e-10 or max(0.,value)>limit**2:
            return False
    return True
