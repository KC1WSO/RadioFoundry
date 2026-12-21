// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// Compact periodic kernels for the isolated Codec 2 voice decoder only.
// Reduce to [-pi/4,pi/4] in two parts to keep phase precision at quadrant boundaries.
#include <math.h>
static float wave(float x, unsigned offset)
{
    if (!isfinite(x)) return NAN;
    if (fabsf(x)>8192.0f) x=fmodf(x,6.28318530718f);
    int n=(int)(x*0.63661977237f + (x>=0 ? .5f : -.5f));
    float t=(x-n*1.5703125f)-n*0.0004838267948966f;
    float u=t*t;
    unsigned q=(unsigned)n+offset;
    float y=(q&1) ? 1+u*(-.5f+u*(.0416666418f+u*(-.0013888397f+u*.0000247609f)))
                  : t+t*u*(-.1666666667f+u*(.00833333333f+u*(-.000198412698f+u*.000002755732f)));
    return q&2 ? -y : y;
}
float voice_sin(float x){return wave(x,0);}
float voice_cos(float x){return wave(x,1);}
