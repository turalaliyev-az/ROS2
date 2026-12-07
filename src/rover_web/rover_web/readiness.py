"""
Motion interlock: may the robot be sent somewhere right now? No ROS here.

The collision monitor and motor_bridge already hold the robot when a safety
input fails, but silently: a goal sent then is accepted, the robot just sits,
and it drives off by itself once the input comes back. Here such a goal is
refused with the reason, and a mission running when a safety input stays
gone for LOST_HOLD_S is cancelled, so the robot never resumes on its own.
"""

# Inputs the robot may not move without: their absence stops it anyway.
LOST_HOLD_S = 3.0
# AMCL position spread above which a goal would be driven from a guess.
MAX_LOCALIZATION_STD = 0.5


def blockers(sensors, people_alive, drive_fault, amcl=None, need_localization=True):
    """
    List why autonomous motion is not possible now (operator's language); [] when it is.

    sensors: {'esp32': bool, 'lidar': bool, ...} live flags; people_alive: the
    collision monitor's people source is live; drive_fault: motor_bridge's latched
    fault or None; amcl: {'std_xy': m} or None.
    """
    reasons = []
    if not sensors.get('esp32'):
        reasons.append('mühərrik platası (ESP32) cavab vermir')
    if not sensors.get('lidar'):
        reasons.append('lidar cavab vermir')
    if not people_alive:
        reasons.append('insan tanıma sistemi cavab vermir')
    if drive_fault is not None:
        reasons.append('ötürücü nasazlığı var (təkərləri yoxlayın, sonra STOP basın)')
    if need_localization:
        if amcl is None:
            reasons.append('robotun xəritədəki yeri bilinmir ("Mövqeyi tap" basın)')
        elif amcl.get('std_xy', 0.0) > MAX_LOCALIZATION_STD:
            reasons.append('robotun yeri dəqiq deyil ("Mövqeyi tap" basın)')
    return reasons


def safety_blockers(sensors, people_alive, drive_fault):
    """Blockers that also end a running mission (localization spread grows while driving)."""
    return blockers(sensors, people_alive, drive_fault, need_localization=False)


class LossWatch:
    """Tells when a safety input has been missing for LOST_HOLD_S during a mission."""

    def __init__(self, hold_s=LOST_HOLD_S):
        self.hold_s = hold_s
        self.since = None

    def update(self, reasons, mission_active, now):
        """Feed the current safety blockers; return them once they've lasted hold_s, else None."""
        if not reasons or not mission_active:
            self.since = None
            return None
        if self.since is None:
            self.since = now
        if now - self.since >= self.hold_s:
            self.since = None
            return reasons
        return None


def refusal_text(reasons):
    return 'Robot hərəkət edə bilməz: ' + '; '.join(reasons) + '.'
