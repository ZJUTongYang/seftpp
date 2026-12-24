# Self-entanglement-free tethered path planning (ICRA 2023 and arXiv 2308.15931), CPU only, no display.
#
#   docker build -t seftpp:demo .            (needs the full git history: do not clone with --depth)
#   docker run --rm seftpp:demo              Table I, resolution 1.0 (18 cells, about 3 min)
#   docker run --rm seftpp:demo python3 docker/run_demo.py --full     all 72 cells (about 40 min)
#   docker run --rm seftpp:demo python3 docker/run_demo.py --fixed    tether shortening without `static`
#   docker run --rm seftpp:demo python3 docker/run_icra.py            code of September 2022
#
# Add -e OUT_DIR=/out -v "$PWD/out:/out" (writable by uid 1000) to keep results.csv and the paths.
FROM ubuntu:22.04
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
      build-essential cmake git libopencv-dev python3 python3-numpy python3-opencv \
 && rm -rf /var/lib/apt/lists/*
WORKDIR /opt/seftpp
COPY . .
# The commit "clean repo" (74c5262) deleted the maps; take them, and the ICRA 2023 version of the code, from the history.
RUN mkdir -p /opt/work/icra && git archive bd8bab4 cpp | tar -x -C /opt/work/icra \
 && cp /opt/work/icra/cpp/map/original_map.bmp /opt/work/original_map.bmp
RUN bash docker/build_variants.sh /opt/seftpp /opt/work
RUN cmake -S /opt/work/icra/cpp -B /opt/work/icra/cpp/build && cmake --build /opt/work/icra/cpp/build -j2
RUN useradd -m demo && chown -R demo /opt/work/icra
USER demo
CMD ["python3", "docker/run_demo.py"]
