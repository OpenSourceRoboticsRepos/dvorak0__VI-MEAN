// Force-included in every C++ translation unit (see g++-compat): brings back the OpenCV 2/3
// C-API constants (CV_BGR2GRAY, CV_AA, CV_CALIB_*, CV_LOAD_IMAGE_*, ...) removed from the
// default OpenCV 4 headers.
#ifdef __cplusplus
#include <opencv2/core/core_c.h>
#include <opencv2/imgproc/types_c.h>
#include <opencv2/imgproc/imgproc_c.h>
#include <opencv2/calib3d/calib3d_c.h>
#include <opencv2/imgcodecs/legacy/constants_c.h>

#include <opencv2/videoio/legacy/constants_c.h>
#endif
