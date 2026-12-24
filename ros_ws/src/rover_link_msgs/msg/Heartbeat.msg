uint32 seq
int64 t_sent_ns
# The operator's e-stop as the base knows it. The e-stop topic is reliable and
# can wait behind a stalled TCP link while heartbeats, sent over UDP, still
# arrive.
# true stops the rover. false says nothing: it is also the default, and what a
# base sends after a restart. It must never clear a stop; only the e-stop topic
# can do that.
bool estop_engaged
