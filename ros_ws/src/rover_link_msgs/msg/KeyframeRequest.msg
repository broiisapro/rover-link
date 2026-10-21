# Receiver-driven keyframe request (base -> rover).
#
# The base-side video receiver sends this when the frame sequence skips, so
# every frame after the gap is suppressed until a keyframe arrives. It repeats
# the request every 150 ms until a keyframe is received; the encoder forces at
# most one keyframe per 200 ms.
int64 t_sent_ns
uint32 last_good_frame_seq
string reason
