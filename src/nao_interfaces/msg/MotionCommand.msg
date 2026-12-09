# Qué debe hacer el MotionEngine de B-Human (nao_bhuman_motion, /motion/command).
#
# Publícalo de forma continua (por ejemplo a 10 Hz o más), aunque no cambie:
# cada mensaje cuenta como latido del behavior. En el robot real, si no llega
# ninguno durante 4 s, B-Human sienta al robot y le quita la rigidez.

# motion (mismos valores que MotionRequest::Motion de B-Human)
uint8 PLAY_DEAD=0   # sin rigidez; si estaba de pie, antes se sienta
uint8 STAND=1       # de pie; si está en el suelo, se levanta solo
uint8 WALK=2        # caminar a `velocity` (walkAtAbsoluteSpeed)

uint8 motion
bool stand_high     # STAND con las rodillas estiradas
# WALK: linear.x adelante, linear.y izquierda (m/s), angular.z giro (rad/s),
# en el marco del robot. B-Human la recorta a su máximo (~0.23 m/s adelante,
# 0.15 atrás, 0.19 de lado, 90°/s).
geometry_msgs/Twist velocity
