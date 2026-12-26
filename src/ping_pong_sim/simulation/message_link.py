"""Messages between a simulated table and a controller in another container.

Each message is a small JSON record, optionally followed by raw picture bytes.
"""

import json
import struct
import threading

SIZES = struct.Struct('!II')
LARGEST_RECORD, LARGEST_PAYLOAD = 64_000_000, 16_000_000


class MessageLink:
    """One connection. Any thread may send; only one thread may receive."""

    def __init__(self, connection):
        self.connection = connection
        self.reader = connection.makefile('rb')
        self.sending = threading.Lock()

    def send(self, record, payload=b''):
        text = json.dumps(record).encode()
        with self.sending:
            self.connection.sendall(SIZES.pack(len(text), len(payload)) + text)
            if payload:
                self.connection.sendall(payload)

    def receive(self):
        """The next (record, payload), or None when the other side has closed."""
        sizes = self.reader.read(SIZES.size)
        if len(sizes) < SIZES.size:
            return None
        text_size, payload_size = SIZES.unpack(sizes)
        if text_size > LARGEST_RECORD or payload_size > LARGEST_PAYLOAD:
            raise ValueError('message is too large')
        text, payload = self.reader.read(text_size), self.reader.read(payload_size)
        if len(text) < text_size or len(payload) < payload_size:
            return None
        return json.loads(text), payload
