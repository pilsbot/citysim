/*
 * Copyright (C) 2007-2008 Dark Sylinc (the Bloom2 shaders of OGRE's samples)
 * Copyright (C) 2017 Open Source Robotics Foundation
 * Copyright (C) 2026 pilsbot
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 */

// The GLSL programs of citysim's bloom pass: Classic citysim's Bloom2
// programs (media/materials/programs/*_ps20.glsl, GLSL 1.20 for OGRE 1),
// ported to GLSL 3.30 for OGRE-Next's GL3+ render system, as ign-rendering's
// own ogre2 passes are written (gaussian_noise_vs.glsl).
//
// Classic rendered into 8-bit textures without sRGB, so its bright pass and
// blend worked on the image's sRGB-encoded values. ign-rendering's ogre2
// cameras render into sRGB textures: sampling one gives linear values,
// writing one encodes them. The programs encode what they sample from the
// camera's image and decode what they write into it, so that the threshold
// and the weights act on the same values as in Classic. The pass's own small
// textures are not sRGB and hold encoded values, as Classic's did.
//
// That holds for mono (L8) cameras too: ign-rendering 6 renders every plain
// camera into an sRGB colour texture (Ogre2RenderTarget::BuildTargetImpl,
// PFG_RGBA8_UNORM_SRGB whatever the image format) and only makes the L8
// image when it copies the texture to memory, decoding it to linear. So a
// mono image is darker than the RGB one, its halo as much as the rest.

#ifndef CITYSIM_BLOOMSHADERS_HH_
#define CITYSIM_BLOOMSHADERS_HH_

namespace citysim
{
namespace bloom_shaders
{
/// \brief The vertex program of every quad pass: the full-screen quad and its
/// texture coordinates.
constexpr const char kQuadVs[] = R"glsl(#version 330
in vec4 vertex;
in vec2 uv0;
uniform mat4 worldViewProj;

out gl_PerVertex
{
  vec4 gl_Position;
};

out block
{
  vec2 uv0;
} outVs;

void main()
{
  gl_Position = worldViewProj * vertex;
  outVs.uv0 = uv0;
}
)glsl";

/// \brief Classic's BrightBloom2_ps20: a high-pass filter of the image.
/// With x = colour - 1: x + mean(-6 x^2 + 2) + 0.6, per channel, clamped by
/// the 8-bit target. A grey above ~0.42 (encoded) passes, white saturates.
constexpr const char kBrightFs[] = R"glsl(#version 330
uniform sampler2D RT;

in block
{
  vec2 uv0;
} inPs;

out vec4 fragColor;

// The sRGB transfer functions.
vec3 toSrgb(vec3 c)
{
  return mix(c * 12.92, 1.055 * pow(c, vec3(1.0 / 2.4)) - 0.055, step(vec3(0.0031308), c));
}

vec3 toLinear(vec3 c)
{
  return mix(c / 12.92, pow((c + 0.055) / 1.055, vec3(2.4)), step(vec3(0.04045), c));
}
void main()
{
  vec3 tex = toSrgb(texture(RT, inPs.uv0).rgb) - 1.0;
  vec3 bright3 = -6.0 * tex * tex + 2.0;
  float bright = dot(bright3, vec3(0.333333));
  fragColor = vec4(clamp(tex + bright + 0.6, 0.0, 1.0), 1.0);
}
)glsl";

/// \brief Classic's BlurH_ps20 and BlurV_ps20 in one: an 11-tap Gaussian blur
/// (stddev 2 taps) along `stepUv`, 0.01 in texture coordinates per tap.
constexpr const char kBlurFs[] = R"glsl(#version 330
uniform sampler2D Blur0;
uniform vec2 stepUv;

in block
{
  vec2 uv0;
} inPs;

out vec4 fragColor;

// f(x) the normal distribution with stddev 2: f(0.5) - f(-0.5), f(1.5) - f(0.5), ...
const float samples[11] = float[11](
  0.01222447, 0.02783468, 0.06559061, 0.12097757, 0.17466632,
  0.19741265,
  0.17466632, 0.12097757, 0.06559061, 0.02783468, 0.01222447);

void main()
{
  vec4 sum = vec4(0.0);
  for (int i = 0; i < 11; i++)
  {
    sum += texture(Blur0, inPs.uv0 + float(i - 5) * stepUv) * samples[i];
  }
  fragColor = sum;
}
)glsl";

/// \brief Classic's Bloom2_ps20: the image times OriginalImageWeight plus the
/// blurred bright pass times BlurWeight.
constexpr const char kCombineFs[] = R"glsl(#version 330
uniform sampler2D RT;
uniform sampler2D Blur1;
uniform float OriginalImageWeight;
uniform float BlurWeight;

in block
{
  vec2 uv0;
} inPs;

out vec4 fragColor;

// The sRGB transfer functions.
vec3 toSrgb(vec3 c)
{
  return mix(c * 12.92, 1.055 * pow(c, vec3(1.0 / 2.4)) - 0.055, step(vec3(0.0031308), c));
}

vec3 toLinear(vec3 c)
{
  return mix(c / 12.92, pow((c + 0.055) / 1.055, vec3(2.4)), step(vec3(0.04045), c));
}
void main()
{
  vec4 sharp = texture(RT, inPs.uv0);
  vec3 blur = texture(Blur1, inPs.uv0).rgb;
  vec3 color = toSrgb(sharp.rgb) * OriginalImageWeight + blur * BlurWeight;
  fragColor = vec4(toLinear(clamp(color, 0.0, 1.0)), sharp.a);
}
)glsl";

}  // namespace bloom_shaders
}  // namespace citysim

#endif  // CITYSIM_BLOOMSHADERS_HH_
