# Lo que ejecuta el MotionEngine de B-Human (nao_bhuman_motion, /motion/status).

# phase (mismos valores que MotionPhase::Type de B-Human)
uint8 PLAY_DEAD=0
uint8 STAND=1
uint8 WALK=2
uint8 KICK=3
uint8 FALL=4            # protegiéndose de una caída
uint8 GET_UP=5          # levantándose
uint8 KEYFRAME_MOTION=6 # p. ej. sentarse
uint8 REPLAY_WALK=7
uint8 PHOTO_MODE=8
uint8 FREEZE=9          # el cuerpo dejó de responder

std_msgs/Header header
uint8 phase
bool is_motion_stable     # el movimiento actual es estable (p. ej. ya terminó de pararse)
bool behavior_timed_out   # no llegó /motion/command en 4 s; B-Human sienta al robot
