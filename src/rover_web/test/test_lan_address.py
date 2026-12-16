"""The addresses the robot's screen and log offer a phone on the same Wi-Fi."""
import pytest

server = pytest.importorskip('rover_web.server')

# This laptop (2026-12-11): Wi-Fi plus two OpenVPN servers on tun0/tun1.
IP_ADDR = """\
1: lo    inet 127.0.0.1/8 scope host lo\\       valid_lft forever preferred_lft forever
3: wlp0s20f3    inet 10.50.82.32/24 brd 10.50.82.255 scope global dynamic wlp0s20f3\\
4: tun0    inet 10.8.0.1/24 brd 10.8.0.255 scope global tun0\\       valid_lft forever
5: tun1    inet 10.8.0.1 peer 10.8.0.2/32 scope global tun1\\       valid_lft forever
"""


def test_only_real_interfaces_are_offered():
    assert server.pick_lan_ips(IP_ADDR, '10.50.82.32') == ['10.50.82.32']


def test_the_outgoing_address_comes_first():
    out = IP_ADDR + '7: enp3s0    inet 192.168.0.5/24 scope global enp3s0\\\n'
    assert server.pick_lan_ips(out, '192.168.0.5') == ['192.168.0.5', '10.50.82.32']
    assert server.pick_lan_ips(out, None) == ['10.50.82.32', '192.168.0.5']


def test_a_vpn_owning_the_default_route_is_not_offered():
    # A phone on the Wi-Fi cannot reach the robot through a tunnel's address.
    assert server.pick_lan_ips(IP_ADDR, '10.8.0.1') == ['10.50.82.32']


def test_no_network_means_nothing_to_offer():
    assert server.pick_lan_ips('1: lo    inet 127.0.0.1/8 scope host lo\n', None) == []
