# Planned foot contact schedule published over a horizon from gait_scheduler

# Constants for trotting
uint8 TROT_FL_RR = 9                 # 0b1001
uint8 TROT_FR_RL = 6                 # 0b0110
uint8 STANCE     = 15                # 0b1111

# Variables in the message
std_msgs/Header header      # Timestamp of when schedule was computed
float64 horizon             # Window, in time (s)
float64[] event_times       # Time of each mode, event_times[k] = start of contacts[k]; event_times[0] = header.stamp
uint8[] contacts            # Same length as event_times; contacts[k] holds from event_times[k] until event_times[k+1]
                            # (the last one until header.stamp + horizon). 4-bit contact mask, 1 = foot in stance:
                            # bit 3 FL, bit 2 FR, bit 1 RL, bit 0 RR (0bXXXX reads FL FR RL RR); leg i: (contacts[k] >> (3 - i)) & 1
string gait_session
uint64 gait_revision
uint64[] phase_ids  # absolute trot half-cycle indices
