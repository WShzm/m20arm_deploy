#pragma once
#include <string>
namespace manipulator {
// Accessed only by the state-machine thread. Unique per inference round.
inline std::string recovery_reference_path;
}
