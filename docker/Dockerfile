# Independent check of the manifold metrics and of the incremental index:
# exhaustive search with distance formulas that do not use the library, on
# random data as in Sec. VI-B of the paper (doi 10.1109/LRA.2026.3747624).
# CPU only, no data to download. From the root of the repository:
#
#   docker build -t nanoflann-check -f docker/Dockerfile .
#   docker run --rm nanoflann-check                       # up to N = 1e5
#   docker run --rm -e MAX_N=1000000 nanoflann-check      # with Table II
#
# The programs are compiled with -march=native, as in the paper: run the image
# on the type of machine that built it.
FROM ubuntu:24.04

RUN apt-get update \
 && apt-get install -y --no-install-recommends g++ python3 \
 && rm -rf /var/lib/apt/lists/*

COPY include /opt/nanoflann/include
COPY docker /opt/nanoflann/docker

RUN cd /opt/nanoflann/docker \
 && F="-std=c++17 -O3 -DNDEBUG -march=native -I/opt/nanoflann/include" \
 && g++ $F verify_exact.cpp -o /usr/local/bin/verify_exact \
 && g++ $F verify_incremental.cpp -o /usr/local/bin/verify_incremental -pthread

RUN mkdir -p /out && chown 1000:1000 /out
USER 1000
ENV OUT=/out MAX_N=100000 REPS=5
CMD ["/opt/nanoflann/docker/run_demo.sh"]
