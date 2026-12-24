# One piece of an encoded video frame with error correction: shard_index 0 to
# k-1 carries data, k to k+m-1 carries parity. Any k shards rebuild the frame.
int64 t_sent_ns
uint32 frame_seq
bool keyframe
uint16 shard_index
uint16 k
uint16 m
uint32 frame_bytes
string codec
# The encoder's target, as in VideoFrame.
uint32 bitrate_kbps
uint8[] data
