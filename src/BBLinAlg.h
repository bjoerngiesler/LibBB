#if !defined(BBLINALG_H)
#define BBLINALG_H

#include <BasicLinearAlgebra.h>

namespace bb {
    // Angles in degrees, always in this order: pitch p (around x), roll r (around y), heading h (around z)
    BLA::Matrix<3,3> eulerToRot(float p, float r, float h);
    void rotToEuler(const BLA::Matrix<3, 3>& A, float &p, float &r, float &h);

    void transformRotation(float pIn, float rIn, float hIn, float pXf, float rXf, float hXf,
                           float& pOut, float& rOut, float& hOut, bool inverse);
    void transformVector(float xIn, float yIn, float zIn, float pXf, float rXf, float hXf,
                         float &xOut, float &yOut, float& zOut, bool inverse);
};

#endif // BBLINALG_H