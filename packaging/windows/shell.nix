{ pkgs ? import <nixpkgs> {} }:

pkgs.mkShell {
  packages = with pkgs; [
    python3
    nsis
    msitools
    gnumake
    pkgsCross.mingw-msvcrt-x86_64.stdenv.cc
  ];
}
