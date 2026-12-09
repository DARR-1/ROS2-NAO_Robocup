# Estado del cuerpo del robot calculado por B-Human (FallDownStateProvider),
# publicado por nao_bhuman_motion en /motion/fall_state en cada ciclo de 12 ms.

# state
uint8 PICKED_UP=0    # levantado: sin peso en los pies
uint8 UPRIGHT=1      # de pie
uint8 STAGGERING=2   # tambaleándose, todavía recuperable
uint8 FALLING=3      # cayendo
uint8 FALLEN=4       # en el suelo
uint8 SQUATTING=5    # agachado (p. ej. tras sentarse)

# direction
uint8 DIRECTION_NONE=0
uint8 DIRECTION_FRONT=1
uint8 DIRECTION_LEFT=2
uint8 DIRECTION_BACK=3
uint8 DIRECTION_RIGHT=4

std_msgs/Header header
uint8 state
uint8 direction                 # hacia dónde cae o cayó
float32 time_since_state_change # s
bool ground_contact             # al menos un pie toca el suelo
float32 torso_roll              # rad, orientación filtrada (InertialData)
float32 torso_pitch             # rad
