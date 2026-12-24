int64 t_sent_ns
float32 window_s
float32 video_rx_kbps
float32 total_rx_kbps
float32 frame_loss_pct
float32 max_gap_ms
# Share of video packets lost on the way, before error correction repairs any.
# NaN when nobody can tell: with whole frames, or before the first shard. It
# starts as 0, which means "no loss", so the sender has to set it every time.
float32 packet_loss_pct
