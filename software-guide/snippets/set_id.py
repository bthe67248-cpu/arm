"""set_id.py - give ONE servo a new ID. Connect only that servo to the bus!

Every new servo ships with the same ID (usually 1). Two servos with the same ID
answer at once and garble each other, so set IDs one servo at a time.
Usage: python set_id.py COM5 1 2      (old id 1 -> new id 2)
"""
import sys
from feetech_bus import FeetechBus, ADDR_ID, ADDR_LOCK

port, old_id, new_id = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
bus = FeetechBus(port)
assert bus.ping(old_id), f"no servo answers as ID {old_id}"
assert not bus.ping(new_id), f"ID {new_id} is already taken on this bus"

bus.write(old_id, ADDR_LOCK, bytes([0]))      # unlock EEPROM
bus.write(old_id, ADDR_ID, bytes([new_id]))   # servo now answers as new_id
bus.write(new_id, ADDR_LOCK, bytes([1]))      # lock EEPROM again
print("pong from new ID:", bus.ping(new_id))
