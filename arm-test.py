"""Small joint sweep in simulation. Start with the base stopped."""
import time
import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
rclpy.init()
n = rclpy.create_node('heavy_arm_test')
names = ['j%d'%i for i in range(1,7)]
pub = {j:n.create_publisher(Float64, '/arm/'+j+'/cmd_pos',10) for j in names}
pos = {}
def read(msg):
    pos.update(zip(msg.name,msg.position))
sub = n.create_subscription(JointState,'/joint_states',read,10)
def wait_for(condition,seconds):
    end=time.monotonic()+seconds
    while time.monotonic()<end:
        rclpy.spin_once(n,timeout_sec=.1)
        if condition():return True
    return False
def target(j,value):
    pub[j].publish(Float64(data=value))
try:
    if not wait_for(lambda:all(j in pos and pub[j].get_subscription_count() for j in names),20):
        raise SystemExit('Check /joint_states and bridge. Seen: '+str(sorted(pos)))
    for j in names:
        if abs(pos[j])>.06:raise SystemExit('Start at zero. Check '+j)
    for j in names:
        for angle in (.18,0.):
            target(j,angle)
            if not wait_for(lambda:abs(pos[j]-angle)<.025,12):
                raise SystemExit(f'{j}: target={angle}, measured={pos[j]}')
            print(f'{j}: target={angle:.2f}, measured={pos[j]:.3f} rad',flush=True)
    print('PASS: j1-j6')
finally:
    if rclpy.ok():
        for j in names:target(j,0.)
        n.destroy_node()
        rclpy.shutdown()
