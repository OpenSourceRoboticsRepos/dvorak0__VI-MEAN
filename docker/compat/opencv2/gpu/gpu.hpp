// Minimal OpenCV-2.4 "cv::gpu" shim for VI-MEAN on OpenCV 4 (ROS Noetic, no CUDA build of OpenCV).
// Only what stereo_mapper uses: GpuMat (pitched device memory), upload/download/setTo, remap.
// Device memory comes from cudaMallocPitch, so the raw .data/.step pointers handed to the
// paper's CUDA kernels (calc_cost.cu) are real, pitched device buffers as with OpenCV 2.4.
// cv::gpu::remap (undistortion of the 376x240 input) is done on the host with cv::remap.
#pragma once
#include <opencv2/opencv.hpp>
#include <cuda_runtime.h>
#include <cstdio>
#include <cstdlib>

namespace cv { namespace gpu {

inline void _chk(cudaError_t e, const char *w)
{
    if (e != cudaSuccess) { fprintf(stderr, "[gpu shim] %s: %s\n", w, cudaGetErrorString(e)); abort(); }
}

class GpuMat
{
  public:
    // Allocation is lazy: stereo_mapper has a global StereoMapper whose GpuMat members are
    // constructed during static initialisation, i.e. possibly before the CUDA fat binary of
    // calc_cost.cu is registered. A CUDA call at that point leaves the kernels/symbols of that
    // module unusable ("invalid device symbol"), so memory is only allocated on first use.
    // .data and .step are proxies that trigger the allocation and convert to uchar* / size_t.
    struct DataP { GpuMat *m; operator uchar *() const { m->ensure(); return m->ptr_; } };
    struct StepP { GpuMat *m; operator size_t() const { m->ensure(); return m->step_; } };

    int rows = 0, cols = 0, type_ = 0;
    DataP data{this};
    StepP step{this};

    GpuMat() {}
    GpuMat(int r, int c, int t) : rows(r), cols(c), type_(t) {}
    GpuMat(const GpuMat &) = delete;
    GpuMat &operator=(const GpuMat &) = delete;
    ~GpuMat() { release(); }

    void release()
    {
        if (ptr_) cudaFree(ptr_);
        ptr_ = nullptr; step_ = 0;
    }
    void ensure()
    {
        if (ptr_ || rows <= 0 || cols <= 0) return;
        void *p = nullptr;
        _chk(cudaMallocPitch(&p, &step_, (size_t)cols * CV_ELEM_SIZE(type_), rows), "cudaMallocPitch");
        ptr_ = (uchar *)p;
    }
    void create(int r, int c, int t)
    {
        if (ptr_ && r == rows && c == cols && t == type_) return;
        release();
        rows = r; cols = c; type_ = t;
        ensure();
    }
    int type() const { return type_; }
    size_t elemSize() const { return CV_ELEM_SIZE(type_); }
    cv::Size size() const { return cv::Size(cols, rows); }
    bool empty() const { return rows <= 0 || cols <= 0; }

    void upload(const cv::Mat &m)
    {
        create(m.rows, m.cols, m.type());
        _chk(cudaMemcpy2D(ptr_, step_, m.data, m.step, cols * elemSize(), rows, cudaMemcpyHostToDevice), "upload");
    }
    void download(cv::Mat &m)
    {
        ensure();
        m.create(rows, cols, type_);
        _chk(cudaMemcpy2D(m.data, m.step, ptr_, step_, cols * elemSize(), rows, cudaMemcpyDeviceToHost), "download");
    }
    GpuMat &setTo(const cv::Scalar &s)
    {
        ensure();
        if (s[0] == 0 && s[1] == 0 && s[2] == 0 && s[3] == 0)
            _chk(cudaMemset2D(ptr_, step_, 0, cols * elemSize(), rows), "setTo");
        else
        {
            cv::Mat h(rows, cols, type_, s);
            upload(h);
        }
        return *this;
    }

  private:
    uchar *ptr_ = nullptr;
    size_t step_ = 0;
};

inline void remap(GpuMat &src, GpuMat &dst, GpuMat &xmap, GpuMat &ymap,
                  int interpolation, int borderMode = cv::BORDER_CONSTANT, const cv::Scalar &borderValue = cv::Scalar())
{
    cv::Mat s, mx, my, d;
    src.download(s);
    xmap.download(mx);
    ymap.download(my);
    cv::remap(s, d, mx, my, interpolation, borderMode, borderValue);
    dst.upload(d);
}

}} // namespace cv::gpu
