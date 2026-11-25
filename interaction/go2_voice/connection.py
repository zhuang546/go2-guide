"""Go2 WebRTC connection with a route-derived local IPv4 ICE candidate.

We verified that aiortc's default ICE candidate set (Wi-Fi + Ethernet) can
stall at `checking` on our multi-homed Ubuntu workstation. Restricting host
candidates to the local source IP of the route to the robot fixed the issue.
This process-scoped aioice workaround is NOT a persistent network setting.
"""

from __future__ import annotations

import socket
from contextlib import asynccontextmanager
from typing import AsyncIterator

import aioice.ice
from unitree_webrtc_connect import UnitreeWebRTCConnection, WebRTCConnectionMethod

from .config import Settings


def local_source_ip(robot_ip: str) -> str:
    """Ask the OS routing table which IPv4 address reaches the controller."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.connect((robot_ip, 9991))
        return sock.getsockname()[0]


@asynccontextmanager
async def open_robot(settings: Settings) -> AsyncIterator[UnitreeWebRTCConnection]:
    """Connect, validate the WebRTC data channel, and close cleanly.

    Use a single WebRTC connection at a time. The ICE override affects the
    current Python process and is restored after disconnect.
    """
    local_ip = local_source_ip(settings.robot_ip)
    print(f"Go2 controller: {settings.robot_ip} | local source: {local_ip}")

    original = aioice.ice.get_host_addresses
    aioice.ice.get_host_addresses = (
        lambda use_ipv4, use_ipv6: [local_ip] if use_ipv4 else []
    )
    robot = UnitreeWebRTCConnection(
        WebRTCConnectionMethod.LocalSTA,
        ip=settings.robot_ip,
        aes_128_key=settings.aes_key,
    )
    try:
        await robot.connect()
        yield robot
    finally:
        try:
            await robot.disconnect()
        finally:
            aioice.ice.get_host_addresses = original
