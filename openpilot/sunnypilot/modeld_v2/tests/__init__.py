import os

# These tests write model queues through tinygrad's host mapping (as modeld does on the device). On a dev box with a
# GPU tinygrad would default to it, where that mapping is a copy and the writes are lost; run them on CPU.
os.environ.setdefault("DEV", "CPU")
