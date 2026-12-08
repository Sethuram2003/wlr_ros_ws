# A piece of audio: microphone (audio/mic) or sound to play on the phone (audio/play).
std_msgs/Header header   # stamp: time of the first sample
uint32 sample_rate       # Hz, e.g. 48000
uint8 channels           # interleaved
string encoding          # "S16LE": signed 16-bit little-endian, the only one the phone plays
uint8[] data
