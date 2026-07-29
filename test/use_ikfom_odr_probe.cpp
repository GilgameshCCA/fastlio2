#include "use-ikfom.hpp"

// Returns one IKFoM value from a second translation unit for the ODR check.
double useIkfomOdrProbe() {
  return process_noise_cov().trace();
}
