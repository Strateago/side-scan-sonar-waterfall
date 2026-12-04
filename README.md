# Side-scan sonar waterfall in C++ / OpenCV

Reads raw side-scan sonar data from a Klein System 5000 (`.sdf` file), builds the waterfall image of the seabed and corrects it for slant range. Done as an individual graded lab (TP) for the C++ course at ENSTA (Brest), November 2026.

![Slant-range-corrected waterfall: a shipwreck on the seabed](docs/waterfall_slant_corrected.jpg)

## What the program does

1. **Binary parsing.** Reads the `.sdf` file ping by ping: checks the `0xFFFFFFFF` page marker and the page version (5000), maps the 256-byte header to a C++ struct and loads the 10 sample channels (5 port, 5 starboard).
2. **Waterfall.** For every beam flagged in `beamsToDisplay`, puts the port samples above the track and the starboard samples below it, one column per beam.
3. **Bottom detection.** For each column and side, finds the first sample where a 3-sample moving average goes above a threshold. That sample is the first return from the seabed, which gives the altitude of the towfish.
4. **Slant-range correction.** Moves each sample from slant range to horizontal (ground) range, `r_slant = sqrt(r_ground² + altitude²)`. This removes the dark water column in the middle of the image and puts the seabed at its true distance from the track.
5. **Gain correction.** Divides each row by its mean intensity (and scales it to 80) to compensate for the loss of signal with range.
6. **Aspect ratio.** Resizes the image along the track by `dx/dy` so that both axes have the same scale, then saves the images with OpenCV.

| Before correction (water column in the middle) | After slant-range correction |
|---|---|
| ![Raw waterfall](docs/waterfall_raw.jpg) | ![Corrected waterfall](docs/waterfall_slant_corrected.jpg) |

## Build and run

Requires a C++ compiler, CMake ≥ 3.10 and OpenCV 4.

```bash
mkdir build && cd build
cmake ..
make
./tp5 path/to/file.sdf    # writes output.jpeg and output_proj.jpeg
```

The sonar recording used for the figures (about 400 MB) was provided by the course and is not included in this repository.

## Stack

C++ · OpenCV · CMake · binary file I/O
