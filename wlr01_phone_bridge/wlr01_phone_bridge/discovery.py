"""Finds phones running the WLR-01 app on the local network (Bonjour / mDNS, service `_wlr01._tcp`)."""

from __future__ import annotations

import time

from .protocol import SERVICE_TYPE


def find_phones(timeout: float = 3.0) -> list[dict]:
    """[{'name': namespace, 'host': ip, 'port': port}]; empty if python3-zeroconf is missing or none answer."""
    try:
        from zeroconf import ServiceBrowser, ServiceListener, Zeroconf
    except ImportError:
        return []

    found: dict[str, dict] = {}

    class Listener(ServiceListener):
        def add_service(self, zc, type_, name):
            info = zc.get_service_info(type_, name, timeout=int(timeout * 1000))
            if info is None:
                return
            ips = [a for a in info.parsed_addresses() if ':' not in a] or info.parsed_addresses()
            if ips:
                found[name] = {'name': name.removesuffix('.' + type_), 'host': ips[0], 'port': info.port}

        def update_service(self, zc, type_, name):
            self.add_service(zc, type_, name)

        def remove_service(self, zc, type_, name):
            found.pop(name, None)

    zc = Zeroconf()
    try:
        ServiceBrowser(zc, SERVICE_TYPE, Listener())
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not found:
            time.sleep(0.1)
        time.sleep(0.2)  # a moment for a second phone to answer
    finally:
        zc.close()
    return sorted(found.values(), key=lambda p: p['name'])
