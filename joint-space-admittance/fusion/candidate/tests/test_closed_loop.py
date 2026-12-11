"""闭环仿真（每项几分钟）。加 --runslow 运行。数值结果在 docs 的输出文件里；这里只确认全部断言通过。"""
import pytest


@pytest.mark.slow
def test_left_arm_joint_chain_closed_loop(tmp_path):
    import joint_chain_sim
    report, lines = joint_chain_sim.main(tmp_path)
    assert lines[-1] == 'ALL PASSED' and (tmp_path / '离线仿真输出_左臂关节链.txt').exists()
    assert report['M 退回后引擎状态 / 0.6 s 之后的关节漂移 deg / 退回后发出的非终批次数'][0] == 'DONE'


@pytest.mark.slow
def test_cartesian_chain_closed_loop():
    import cartesian_sim
    report, lines = cartesian_sim.main()
    assert lines[-1] == 'ALL PASSED'
