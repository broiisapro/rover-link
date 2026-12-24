uint32 seq
int64 t_sent_ns
# The operator's e-stop as the base knows it. The e-stop topic is reliable and
# can wait behind a stalled TCP link while heartbeats, sent over UDP, still
# arrive.
bool estop_engaged
