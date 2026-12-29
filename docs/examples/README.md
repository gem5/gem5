# Developer examples

These files were previously in `util/emacs`, `util/vi` and
`util/crosstool-ng`. Update any local scripts that use those paths.

## Editor settings

The examples follow the [contributor guide](../../CONTRIBUTING.md#ccpp).
Run the [pre-commit checks](../../CONTRIBUTING.md#using-pre-commit) before
submitting changes.

### Emacs

In a C++ buffer using CC Mode, use `M-x load-file` to load
[`m5-c-style.el`](m5-c-style.el). Then run `M-x c-set-style` and enter
`m5`. The style uses four spaces per indentation level and keeps namespace
contents at the enclosing indentation level.

### Vim

From the repository root, open a C++ file and run the following command.

```vim
:source docs/examples/vimrc
```

The [Vim example](vimrc) expands tabs to four spaces, sets the text width
to 79 columns and highlights tabs and trailing whitespace. These settings
apply to the current buffer. Leave literal tabs enabled for Makefile recipes.

## Cross-compilation

To build the guest [`m5` utility](../../util/m5/README.md#scons-variables)
with an installed cross-compiler, choose the guest ABI and set its
`CROSS_COMPILE` prefix, including the trailing dash. For example, from
the repository root, an AArch64 Linux build uses the following commands.

```sh
cd util/m5
aarch64-linux-gnu-gcc -dumpmachine
scons arm64.CROSS_COMPILE=aarch64-linux-gnu- build/arm64/out/m5
```

### Building a compiler with crosstool-NG

The [six Linux presets](crosstool-ng/) are historical examples. They
cover AArch64, 32-bit Arm, little-endian MIPS, PowerPC, RISC-V and
SPARC. A compiler target does not imply that `m5` has a matching ABI.

To inspect a preset, install [crosstool-NG][ct-ng] and start in the gem5
repository root. Use a separate working directory for each target.

```sh
preset="$PWD/docs/examples/crosstool-ng/aarch64-linux-gnu.defconfig"
mkdir -p "$HOME/ct-ng/aarch64"
cd "$HOME/ct-ng/aarch64"
cp "$preset" defconfig
ct-ng defconfig
ct-ng show-tuple
ct-ng menuconfig
```

With crosstool-NG 1.27.0, the AArch64 preset reports
`aarch64-linux-gnu`. The historical `arm-linux-gnueabihf.defconfig`
reports `arm-linux-gnueabi` with that version. If you need hard-float
Arm, select a matching ABI in `menuconfig` and check the result with
`ct-ng show-tuple` before building.

Check the target tuple, compiler versions and installation prefix before
running `ct-ng build`. Add the installed toolchain's `bin` directory to
`PATH` and use its actual prefix in the `m5` build. Record the crosstool-NG
version and generated `.config` to reproduce the build.

[ct-ng]: https://crosstool-ng.github.io/docs/configuration/
