#pragma once

/// Two arms of 1 m and 0.5 m in a row, both turning around z, with a racket that points up.
constexpr char kTwoJointArm[] =
  R"(<robot name="two_joints">
  <link name="table"/><link name="upper"/><link name="lower"/><link name="racket"/>
  <joint name="shoulder" type="revolute">
    <parent link="table"/><child link="upper"/><origin xyz="0 0 1"/><axis xyz="0 0 1"/>
    <limit lower="-3" upper="3" velocity="1" effort="1"/>
  </joint>
  <joint name="elbow" type="revolute">
    <parent link="upper"/><child link="lower"/><origin xyz="1 0 0"/><axis xyz="0 0 1"/>
    <limit lower="-3" upper="3" velocity="1" effort="1"/>
  </joint>
  <joint name="grip" type="fixed">
    <parent link="lower"/><child link="racket"/><origin xyz="0.5 0 0" rpy="0 -1.5707963267948966 0"/>
  </joint>
</robot>)";
