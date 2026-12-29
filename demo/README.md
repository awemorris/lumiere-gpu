Vulkan Demos
============

Small full-screen programs that use only Vulkan 1.0 and draw straight to a
display through `VK_KHR_display`, with no window system.  They do not talk to
the kernel themselves and need no desktop; any Vulkan driver that offers
`VK_KHR_display` (with `VK_KHR_surface` and `VK_KHR_swapchain`) can run them.

| Demo | What it shows |
| :--- | :--- |
| [`cube/`](cube/) | A turning cube with the digits 1 to 6 on its faces |
| [`aurora/`](aurora/) | An animated character that idles, walks, runs, jumps, waves and dances while it slowly turns |

## Requirements

- A C compiler and `make`
- The Vulkan headers and loader (for example the `libvulkan-dev` package)
- For the display: a driver with `VK_KHR_display`, a connected display, and no
  desktop holding it (run from a text console)

The SPIR-V of the shaders is committed, so no shader compiler is needed to
build.  `make shaders` rebuilds it with `glslangValidator` and `spirv-val`.

## Build and Run

```
make -C demo/cube           # build into build/demo/cube/
make -C demo/cube run       # show it full screen; Ctrl+C ends it
make -C demo/cube check     # draw a few frames offscreen and check the picture

make -C demo/aurora run     # the same targets for the model demo
```

## Options

| Option | Meaning |
| :--- | :--- |
| (none) | Full screen on the first display of the GPU, at its preferred mode |
| `--frames=N` | End after N frames (0, the default, runs until Ctrl+C) |
| `--size=WxH` | The display mode, or the image size offscreen (default 640x480) |
| `--gpu=N` | Use the N-th Vulkan physical device |
| `--offscreen` | Draw into an image, without a display |
| `--save=FILE` | Write the last offscreen frame as a PPM file |
| `--time=S` | Draw every offscreen frame at S seconds |
| `--list` | List the GPUs, displays and modes |
| `--help` | Show the usage |
| `--model=DIR` | aurora: another model directory (default `demo/aurora/model`) |
| `--clip=NAME` | aurora: repeat one clip (Idle, Walk, Run, Jump, Wave, Dance, Twirl or Cheer) |

While showing, a demo prints its frame rate once a second.

## Layout

`common/` holds what the demos share: the display selection and swapchain
(`display.c`) and the device, render target and frame loop (`app.c`).  Each
demo's directory holds its own drawing, shaders and Makefile.

`aurora/model/` holds the character as a text model, its skeleton and clips,
and its texture, under the zlib license in `aurora/model/LICENSE`.  `aurora`
draws every material unlit, as this model asks.
