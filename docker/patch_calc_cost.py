#!/usr/bin/env python3
"""Port stereo_mapper/src/calc_cost.cu from CUDA texture *references* to texture *objects*.

Texture references were removed in CUDA 12 and the current NVIDIA driver (595, CUDA 13) rejects
them at run time (cudaBindTexture2D -> cudaErrorInvalidTexture, code 18) even for a CUDA 11.8
binary. The kernels are left untouched: `tex2D(tex2Dleft, x, y)` is mapped by a macro onto
`tex2D<float>(tex2Dleft_obj, x, y)`, where tex2Dleft_obj is a __device__ cudaTextureObject_t
filled with cudaMemcpyToSymbol. Same sampler state as the original (border addressing,
linear filtering, unnormalized coordinates, pitch-linear float image)."""
import sys, re

p = sys.argv[1]
s = open(p).read()

decl_old = ("texture<float, cudaTextureType2D, cudaReadModeElementType> tex2Dleft;\n"
            "texture<float, cudaTextureType2D, cudaReadModeElementType> tex2Dright;\n")
decl_new = r'''__device__ cudaTextureObject_t tex2Dleft_obj;
__device__ cudaTextureObject_t tex2Dright_obj;
static cudaTextureObject_t h_tex2Dleft = 0, h_tex2Dright = 0;
#define tex2D(t, x, y) tex2D<float>(t##_obj, (x), (y))

static cudaTextureObject_t vimean_make_tex(void *ptr, size_t pitch)
{
    cudaResourceDesc res;
    memset(&res, 0, sizeof(res));
    res.resType = cudaResourceTypePitch2D;
    res.res.pitch2D.devPtr = ptr;
    res.res.pitch2D.desc = cudaCreateChannelDesc<float>();
    res.res.pitch2D.width = WIDTH;
    res.res.pitch2D.height = HEIGHT;
    res.res.pitch2D.pitchInBytes = pitch;
    cudaTextureDesc td;
    memset(&td, 0, sizeof(td));
    td.addressMode[0] = cudaAddressModeBorder;
    td.addressMode[1] = cudaAddressModeBorder;
    td.filterMode = cudaFilterModeLinear;
    td.readMode = cudaReadModeElementType;
    td.normalizedCoords = 0;
    cudaTextureObject_t t = 0;
    checkCudaErrors(cudaCreateTextureObject(&t, &res, &td, NULL));
    return t;
}
'''
assert decl_old in s
s = s.replace(decl_old, decl_new)

# host-side binding block in ad_calc_cost(): from the first cudaUnbindTexture to the last assert(offset == 0)
start = s.index("    checkCudaErrors(cudaUnbindTexture(tex2Dleft));")
end_marker = "checkCudaErrors(cudaBindTexture2D(&offset, tex2Dright"
end = s.index("assert(offset == 0);", s.index(end_marker)) + len("assert(offset == 0);")
bind_new = '''    if (h_tex2Dleft) cudaDestroyTextureObject(h_tex2Dleft);
    if (h_tex2Dright) cudaDestroyTextureObject(h_tex2Dright);
    h_tex2Dleft = vimean_make_tex(img_l, pitch_img_l);
    h_tex2Dright = vimean_make_tex(img_r, pitch_img_r);
    checkCudaErrors(cudaMemcpyToSymbol(tex2Dleft_obj, &h_tex2Dleft, sizeof(cudaTextureObject_t)));
    checkCudaErrors(cudaMemcpyToSymbol(tex2Dright_obj, &h_tex2Dright, sizeof(cudaTextureObject_t)));

    dim3 numThreads = dim3(DEP_CNT, 1, 1);
    dim3 numBlocks = dim3(iDivUp(WIDTH, DEP_CNT), HEIGHT);'''
s = s[:start] + bind_new + s[end:]
assert "cudaBindTexture2D" not in s and "cudaUnbindTexture" not in s
open(p, 'w').write(s)
print("patched", p, "tex2D uses:", len(re.findall(r'tex2D\(tex2D', s)))
