{ pkgs }:
pkgs.stdenv.mkDerivation {
  pname = "driving-lab-road";
  version = "1";
  dontUnpack = true;
  buildPhase = ''
    $CC -std=c99 -O2 -ffp-contract=off -fPIC -shared \
      ${./road_query.c} -o road_query.so
  '';
  installPhase = ''
    install -Dm755 road_query.so "$out/lib/road_query.so"
  '';
}
