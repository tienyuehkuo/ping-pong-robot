#pragma once

#include <Eigen/Core>

namespace node_tools
{

/// Makes a message with x, y and z, such as a Point or a Vector3.
template<typename Message>
Message to_message(const Eigen::Vector3d & vector)
{
  Message message;
  message.x = vector.x();
  message.y = vector.y();
  message.z = vector.z();
  return message;
}

template<typename Message>
Eigen::Vector3d to_vector(const Message & message)
{
  return {message.x, message.y, message.z};
}

}  // namespace node_tools
