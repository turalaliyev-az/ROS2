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


OPERATOR_STOP = 'STOP basılıb ("Davam et" basın)'


def guard_problems(guard, seen):
    """
    Say why rover_depth's motion_guard holds every motion now; [] when it does not.

    guard: its latest /safety/guard report (dict) or None when none is fresh;
    seen: one was ever heard (a robot started without it, a simulation, has
    nothing to miss; on the robot every command goes through it).
    """
    if guard is None:
        return ['hərəkət qoruyucusu (motion_guard) cavab vermir'] if seen else []
    if guard.get('direction') == 'reversed':
        # The scan moved as if the robot were turned round: the profile has the
        # camera on the wrong end of the drive (the front follows it).
        return ['robot təkərlərin dediyinin əksinə getdi: kameranın yeri səhv qeyd olunub '
                '(Ayarlar → Robot → Kamera: ötürücünün hansı tərəfinə baxır)']
    return []


def blockers(sensors, people_alive, drive_fault, amcl=None, need_localization=True,
             operator_stop=False, guard=(), scan_confirmed=False):
    """
    List why autonomous motion is not possible now (operator's language); [] when it is.

    sensors: {'esp32': bool, 'lidar': bool, ...} live flags; people_alive: the
    collision monitor's people source is live; drive_fault: motor_bridge's latched
    fault or None; amcl: {'std_xy': m} or None; operator_stop: the panel's STOP
    is held; guard: guard_problems(); scan_confirmed: rover_localization's
    loc_keeper has the scan fitting the map where AMCL has the robot (AMCL's
    own spread then says nothing: it grows while driving, 0.45 m seen).
    """
    reasons = [OPERATOR_STOP] if operator_stop else []
    if not sensors.get('esp32'):
        reasons.append('mühərrik platası (ESP32) cavab vermir')
    if not sensors.get('lidar'):
        reasons.append('lidar cavab vermir')
    if not people_alive:
        reasons.append('insan tanıma sistemi cavab vermir')
    if drive_fault is not None:
        reasons.append('ötürücü nasazlığı var '
                       '(təkərləri yoxlayın, sonra STOP və "Davam et" basın)')
    reasons.extend(guard)
    if need_localization:
        if amcl is None:
            reasons.append('robotun xəritədəki yeri bilinmir ("Mövqeyi tap" basın)')
        elif amcl.get('std_xy', 0.0) > MAX_LOCALIZATION_STD and not scan_confirmed:
            reasons.append('robotun yeri dəqiq deyil ("Mövqeyi tap" basın)')
    return reasons


def safety_blockers(sensors, people_alive, drive_fault, guard=()):
    """Blockers that also end a running mission (localization spread grows while driving)."""
    return blockers(sensors, people_alive, drive_fault, need_localization=False, guard=guard)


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
