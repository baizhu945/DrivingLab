{ pkgs }:
pkgs.stdenv.mkDerivation {
  pname = "driving-lab-road";
  version = "1";
  dontUnpack = true;
  buildPhase = ''
    $CC -std=c99 -O2 -ffp-contract=off -fPIC -shared \
      ${./road_query.c} -o road_query.so
    $CC -std=c99 -O2 -fPIC -shared ${./track_draw.c} -o track_draw.so
  '';
  installPhase = ''
    install -Dm755 road_query.so "$out/lib/road_query.so"
    install -Dm755 track_draw.so "$out/lib/track_draw.so"
  '';
}
