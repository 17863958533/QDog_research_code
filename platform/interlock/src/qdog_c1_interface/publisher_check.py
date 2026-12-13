"""Bounded, fail-closed arm-time check of the actual ROS velocity topic."""
import socket
import xmlrpc.client
from urllib.parse import urlsplit


class TimeoutTransport(xmlrpc.client.Transport):
    def __init__(self, timeout):
        super().__init__()
        self.timeout = timeout

    def make_connection(self, host):
        connection = super().make_connection(host)
        connection.timeout = self.timeout
        return connection


def validate_publishers(state, topic, own_node):
    if not isinstance(state, (list, tuple)) or len(state) != 3 or not isinstance(state[0], (list, tuple)):
        return False, 'velocity_publisher_query_invalid', []
    publishers = set()
    for entry in state[0]:
        if not isinstance(entry, (list, tuple)) or len(entry) != 2:
            return False, 'velocity_publisher_query_invalid', []
        name, nodes = entry
        if name != topic:
            continue
        if not isinstance(nodes, (list, tuple)) or any(not isinstance(n, str) or not n.startswith('/') for n in nodes):
            return False, 'velocity_publisher_query_invalid', []
        publishers.update(nodes)
    foreign = publishers - {own_node}
    if foreign:
        return False, 'foreign_velocity_publishers: ' + ', '.join(sorted(foreign)), sorted(publishers)
    if publishers != {own_node}:
        return False, 'velocity_publisher_registration_unknown', sorted(publishers)
    return True, 'sole_velocity_publisher_confirmed', sorted(publishers)


def query_publishers(master_uri, topic, own_node, timeout=.4):
    try:
        if urlsplit(master_uri).scheme != 'http':
            raise ValueError('Unsupported ROS Master URI')
        with xmlrpc.client.ServerProxy(master_uri, transport=TimeoutTransport(timeout), allow_none=True) as proxy:
            reply = proxy.getSystemState(own_node)
        if not isinstance(reply, (list, tuple)) or len(reply) != 3 or reply[0] != 1:
            raise ValueError('ROS Master query unsuccessful')
        return validate_publishers(reply[2], topic, own_node)
    except (OSError, socket.timeout, xmlrpc.client.Error, ValueError, TypeError):
        return False, 'velocity_publisher_query_unknown', []
