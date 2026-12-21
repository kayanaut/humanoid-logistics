std_msgs/Header header
string mission_id
uint8 IDLE=0
uint8 RUNNING=1
uint8 SUCCEEDED=2
uint8 FAILED=3
uint8 CANCELED=4
uint8 PAUSED=5        # the skills are canceled; a resume starts the current step again
uint8 RECOVERING=6    # a step failed and is tried again, or the mission aborts safely
uint8 state
string current_step
float32 progress
string message
