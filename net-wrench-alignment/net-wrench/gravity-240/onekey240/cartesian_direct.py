"""Field operator's Cartesian server entry for the dedicated absolute-pose planner."""
from pathlib import Path
from hashlib import sha256


def main():
    from integ_operator_web.cartesian import real_distance
    from robot_cartesian_motion import motion
    from robot_cartesian_motion.node import main as serve
    active = Path(real_distance.__file__).resolve()
    expected = Path(__file__).resolve().parent/'overlay/integ_operator_web/cartesian/real_distance.py'
    if (active != expected or motion.RealDistanceSource is not real_distance.RealDistanceSource or
            sha256(active.read_bytes()).hexdigest() != '7e21c08b77a44c6e50b48cefcf1c2d47384f8de9efeda60c40ec55c5e4740bc5'):
        raise RuntimeError('笛卡尔服务未使用本轮单段规划器')
    serve()


if __name__ == '__main__':
    main()
