"""Zero the index_pos field of a (truncated) ROS bag v2.0 so `rosbag reindex` accepts it."""
import struct, sys
path = sys.argv[1]
with open(path, 'r+b') as f:
    head = f.read(4096)
    assert head.startswith(b'#ROSBAG V2.0\n'), 'not a rosbag v2.0 file'
    i = head.find(b'index_pos=')
    assert i > 0
    old = struct.unpack('<Q', head[i + 10:i + 18])[0]
    f.seek(i + 10); f.write(struct.pack('<Q', 0))
    print('[unindex] %s: index_pos %d -> 0' % (path, old))
