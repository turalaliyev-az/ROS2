from rover_web.ros_side import drive_fault_text


def test_stall_names_the_wheel_and_speeds():
    text = drive_fault_text({'wheel': 'left', 'target': -0.51, 'measured': 0.0})
    assert text.startswith('Sol təkər hərəkət etmir') and '0.51' in text


def test_each_kind_has_its_own_message():
    kinds = ('stall', 'reverse', 'overspeed', 'encoder_gyro', 'control_timeout')
    texts = {k: drive_fault_text({'wheel': 'right', 'kind': k, 'target': 0.3, 'measured': 0.9})
             for k in kinds}
    assert len(set(texts.values())) == 5
    assert 'naqilləri' in texts['reverse'] and texts['reverse'].startswith('Sağ təkər')
    assert 'enkoder' in texts['encoder_gyro'].lower()
    assert 'ESP32' in texts['control_timeout']


def test_unknown_wheel_and_kind_still_read_well():
    text = drive_fault_text({'wheel': None, 'kind': 'something new'})
    assert text.startswith('Təkərlərdən biri hərəkət etmir')
