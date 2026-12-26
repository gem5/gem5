    # -*- mode:python -*-

# Copyright (c) 2013, 2015-2020, 2023, 2025-2026 Arm Limited
# All rights reserved.
#
# The license below extends only to copyright in the software and shall
# not be construed as granting a license to any other intellectual
# property including but not limited to intellectual property relating
# to a hardware implementation of the functionality of the software
# licensed hereunder.  You may use the software subject to the license
# terms below provided that you ensure that this notice is replicated
# unmodified and in its entirety in all distributions of the software,
# modified or unmodified, in source code or in binary form.
#
# Copyright (c) 2011 Advanced Micro Devices, Inc.
# Copyright (c) 2009 The Hewlett-Packard Development Company
# Copyright (c) 2004-2005 The Regents of The University of Michigan
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are
# met: redistributions of source code must retain the above copyright
# notice, this list of conditions and the following disclaimer;
# redistributions in binary form must reproduce the above copyright
# notice, this list of conditions and the following disclaimer in the
# documentation and/or other materials provided with the distribution;
# neither the name of the copyright holders nor the names of its
# contributors may be used to endorse or promote products derived from
# this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
# A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
# OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
# SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
# LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
# DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
# THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
# (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
# OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

###################################################
#
# SCons top-level build description (SConstruct) file.
#
#
# Examples:
#
#   The following two commands are equivalent.  The '-u' option tells
#   scons to search up the directory tree for this SConstruct file.
#   % cd <path-to-src>/gem5 ; scons build/X86/gem5.debug
#   % cd <path-to-src>/gem5/build/X86; scons -u gem5.debug
#
#   The following two commands are equivalent and demonstrate building
#   in a directory outside of the source tree.  The '-C' option tells
#   scons to chdir to the specified directory to find this SConstruct
#   file.
#   % cd <path-to-src>/gem5 ; scons /local/foo/build/X86/gem5.debug
#   % cd /local/foo/build/X86; scons -C <path-to-src>/gem5 gem5.debug
#
# You can use 'scons -H' to print scons options.  If you're in this
# 'gem5' directory (or use -u or -C to tell scons where to find this
# file), you can use 'scons -h' to print all the gem5-specific build
# options as well.
#
###################################################

# Global Python imports
import atexit
import itertools
import os
import subprocess
import sys

from os import mkdir, remove, environ, listdir
from os.path import abspath, dirname, expanduser
from os.path import isdir, isfile
from os.path import join, split

import logging
logging.basicConfig()

# SCons imports
import SCons
import SCons.Builder
import SCons.Node
import SCons.Node.FS
import SCons.Tool
from SCons.Errors import UserError as SConsUserError
try:
    # SCons.Errors.SConsEnvironmentError for version > 4.0.0
    from SCons.Errors import SConsEnvironmentError
except ImportError:
    # SCons.Errors.EnvironmentError for version < 4.0.0
    from SCons.Errors import EnvironmentError as SConsEnvironmentError

########################################################################
#
# Command line options.
#
########################################################################

linker_options = ('bfd', 'gold', 'lld', 'mold')

AddOption('--no-colors', dest='use_colors', action='store_false',
          help="Don't add color to abbreviated scons output")
AddOption('--with-cxx-config', action='store_true',
          help="Build with support for C++-based configuration")
AddOption('--ignore-style', action='store_true',
          help='Disable style checking hooks')
AddOption('--linker', action='store', default=None, choices=linker_options,
          help=f'Select which linker to use ({", ".join(linker_options)})')
AddOption('--gold-linker', action='store_const', const='gold', dest='linker',
          help='Use the gold linker. Deprecated: Use --linker=gold')
AddOption('--no-compress-debug', action='store_true',
          help="Don't compress debug info in build files")
AddOption('--with-lto', action='store_true',
          help='Enable Link-Time Optimization')
AddOption('--with-libcxx', action='store_true',
          help='Use libc++ as the C++ standard library (requires Clang)')
AddOption('--verbose', action='store_true',
          help='Print full tool command lines')
AddOption('--without-pch', action='store_true',
          help='Disable precompiled headers for SimObject Python bindings')
AddOption('--without-python', action='store_true',
          help='Build without Python configuration support')
AddOption('--without-tcmalloc', action='store_true',
          help='Disable linking against tcmalloc')
AddOption('--no-omit-frame-pointer', action='store_true',
          help='No omit frame pointer')
AddOption('--with-ubsan', action='store_true',
          help='Build with Undefined Behavior Sanitizer if available')
AddOption('--with-asan', action='store_true',
          help='Build with Address Sanitizer if available')
AddOption('--with-tsan', action='store_true',
          help='Build with Thread Sanitizer if available')
AddOption('--with-systemc-tests', action='store_true',
          help='Build systemc tests')
AddOption('--install-hooks', action='store_true',
          help='Install revision control hooks non-interactively')
AddOption('--limit-ld-memory-usage', action='store_true',
          help='Tell ld, the linker, to reduce memory usage.')
AddOption('--gprof', action='store_true',
          help='Enable support for the gprof profiler')
AddOption('--pprof', action='store_true',
          help='Enable support for the pprof profiler')
AddOption('--debug-fission', action='store_true', help='Enable debug fission')
AddOption('--gdb-index', action='store_true', help='Build GDB index')
# Default to --no-duplicate-sources, but keep --duplicate-sources to opt out
# of this build behavior in case it introduces regressions.
AddOption('--duplicate-sources', action='store_true', default=False,
          dest='duplicate_sources',
          help='Create symlinks to sources in the build directory')
AddOption('--no-duplicate-sources', action='store_false',
          dest='duplicate_sources',
          help='Do not create symlinks to sources in the build directory')
AddOption('--with-salam', action='store_true',
          help='Build with SALAM accelerator-model support (requires LLVM)')
AddOption('--salam-hw-config',
          action='store',
          type='string',
          dest='salam_hw_config',
          default=None,
          metavar='CONFIG',
          help='Use CONFIG as the SALAM hardware profile; '
               'requires --with-salam.')
AddOption('--gcov', action='store_true', default=False,
          help="Build gem5 with symbols used by gcov to enable obtaining code "
          "coverage metrics. This option does not work on Arm hosts.")

# Inject the built_tools directory into the python path.
sys.path[1:1] = [ Dir('#build_tools').abspath ]

# Imports of gem5_scons happen here since it depends on some options which are
# declared above.
from gem5_scons import error, warning, summarize_warnings, parse_build_path
from gem5_scons import TempFileSpawn, EnvDefaults, MakeAction, MakeActionTool
from gem5_scons import kconfig
import gem5_scons
from gem5_scons.builders import ConfigFile, AddLocalRPATH, SwitchingHeaders
from gem5_scons.builders import Blob
from gem5_scons.sources import TagImpliesTool
from gem5_scons.util import compareVersions, readCommand

# Disable warnings when targets can be built with multiple environments but
# with the same actions. This can happen intentionally if, for instance, a
# generated source file is used to build object files in different ways in
# different environments, but generating the source file itself is exactly the
# same. This can be re-enabled from the command line if desired.
SetOption('warn', 'no-duplicate-environment')

Export('MakeAction')

# Patch re.compile to support inline flags anywhere within a RE
# string. Required to use PLY with Python 3.11+.
gem5_scons.patch_re_compile_for_inline_flags()

########################################################################
#
# Set up the main build environment.
#
########################################################################

main = Environment(tools=[
        'default', 'git', TempFileSpawn, EnvDefaults, MakeActionTool,
        ConfigFile, AddLocalRPATH, SwitchingHeaders, TagImpliesTool, Blob
    ])

main.Tool(SCons.Tool.FindTool(['gcc', 'clang'], main))
main.Tool(SCons.Tool.FindTool(['g++', 'clang++'], main))

Export('main')

from gem5_scons.util import get_termcap
termcap = get_termcap()

# Check that we have a C/C++ compiler
if not ('CC' in main and 'CXX' in main):
    error("No C++ compiler installed (package g++ on Ubuntu and RedHat)")

# Find default configuration & binary.
default_target = environ.get('M5_DEFAULT_BINARY', None)
if default_target:
    Default(default_target)

# If no target is set, even a default, print help instead.
if not BUILD_TARGETS:
    warning("No target specified, and no default.")
    SetOption('help', True)

buildopts_dir = Dir('#build_opts')
buildopts = list([f for f in os.listdir(buildopts_dir.abspath) if
        isfile(os.path.join(buildopts_dir.abspath, f))])
buildopts.sort()

buildopt_list = '\n'.join(' ' * 10 + buildopt for buildopt in buildopts)

Help(f"""
Targets:
        To build gem5 using a predefined configuration, use a target with
        a directory called "build" in the path, followed by a directory named
        after a predefined configuration in "build_opts" directory, and then
        the actual target, likely a gem5 binary. For example:

        scons build/ALL/gem5.opt

        The "build" component tells SCons that the next part names an initial
        configuration, and the part after that is the actual target.
        The predefined targets currently available are:

{buildopt_list}

        The extension on the gem5 binary specifies what type of binary to
        build. Options are:

        debug: A debug binary with optimizations turned off and debug info
            turned on.
        opt: An optimized binary with debugging still turned on.
        fast: An optimized binary with debugging, asserts, and tracing
            disabled.

        gem5 can also be built as a static or dynamic library. In that case,
        the extension is determined by the operating system, so the binary type
        is part of the target file name. For example:

        scons build/ARM/libgem5_opt.so

        In MacOS, the extension should change to "dylib" like this:

        scons build/ARM/libgem5_opt.dylib

        To build unit tests, you can use a target like this:

        scons build/RISCV/unittests.debug

        The unittests.debug part of the target is actual a directory which
        holds the results for all the unit tests built with the "debug"
        settings. When that's used as the target, SCons will build all the
        files under that directory, which will run all the tests.

        To build and run an individual test, you can built it's binary
        specifically and then run it manually:

        scons build/SPARC/base/bitunion.test.opt
        build/SPARC/base/bitunion.test.opt

        To generate the compile_commands.json, you can use a target:

        scons build/{{ISA}}/compile_commands.json

        The {{ISA}} is a target Instruction Set Architecture (X86, ARM,
        RISCV, etc.). This command creates a compile_commands.json in the
        respective build directory. You can generate a compile_commands.json
        only with scons version 4.0+.
""", append=True)


########################################################################
#
# Figure out which configurations to set up based on the path(s) of
# the target(s).
#
########################################################################

kconfig_actions = (
    'defconfig',
    'guiconfig',
    'listnewconfig',
    'menuconfig',
    'oldconfig',
    'olddefconfig',
    'savedefconfig',
    'setconfig',
)

Help("""
Kconfig:
        In addition to the default configs, you can also create your own
        configs, or edit one that already exists. To use one of the kconfig
        tools with a particular directory, use a target which is the directory
        to configure, and then the name of the tool. For example, to run
        menuconfig on directory build_foo/bar, run:

        scons menuconfig build_foo/bar

        will set up a build directory in build_foo/bar if one doesn't already
        exist, and open the menuconfig editor to view/set configuration
        values.

Kconfig tools:
        defconfig:
        Set up a config using values specified in a defconfig file, or if no
        value is given, use the default. The second argument specifies the
        defconfig file. A defconfig file in the build_opts directory can be
        implicitly specified in the build path via `build/<defconfig file>/`

        scons defconfig build_foo/bar build_opts/MIPS


        guiconfig:
        Opens the guiconfig editor which will let you view and edit config
        values, and view help text. guiconfig runs as a graphical application.

        scons guiconfig build_foo/bar


        listnewconfig:
        Lists config options which are new in the Kconfig and which are not
        currently set in the existing config file.

        scons listnewconfig build_foo/bar


        menuconfig:
        Opens the menuconfig editor which will let you view and edit config
        values, and view help text. menuconfig runs in text mode.

        scons menuconfig build_foo/bar


        oldconfig:
        Update an existing config by adding settings for new options. This is
        the same as the olddefconfig tool, except it asks what values you want
        for the new settings.

        scons oldconfig build_foo/bar


        olddefconfig:
        Update an existing config by adding settings for new options. This is
        the same as the oldconfig tool, except it uses the default for any new
        setting.

        scons olddefconfig build_foo/bar


        savedefconfig:
        Save a defconfig file which would give rise to the current config.
        For instance, you could use menuconfig to set up a config how you want
        it with the options you cared about, and then use savedefconfig to save
        a minimal config file. These files would be suitable to use in the
        defconfig directory. The second argument specifies the filename for
        the new defconfig file.

        scons savedefconfig build_foo/bar new_def_config


        setconfig:
        Set values in an existing config directory as specified on the command
        line. For example, to enable gem5's built in systemc kernel:

        scons setconfig build_foo/bar USE_SYSTEMC=y
""", append=True)

# Take a list of paths (or SCons Nodes) and return a list with all
# paths made absolute and ~-expanded.  Paths will be interpreted
# relative to the launch directory unless a different root is provided

def makePathAbsolute(path, root=GetLaunchDir()):
    return abspath(os.path.join(root, expanduser(str(path))))
def makePathListAbsolute(path_list, root=GetLaunchDir()):
    return [makePathAbsolute(p, root) for p in path_list]

if BUILD_TARGETS and BUILD_TARGETS[0] in kconfig_actions:
    # The build targets are really arguments for the kconfig action.
    kconfig_args = BUILD_TARGETS[:]
    BUILD_TARGETS[:] = []

    kconfig_action = kconfig_args[0]
    if len(kconfig_args) < 2:
        error(f'Missing arguments for kconfig action {kconfig_action}')
    dir_to_configure = makePathAbsolute(kconfig_args[1])

    kconfig_args = kconfig_args[2:]

    variant_paths = {dir_to_configure}
else:
    # Each target must have 'build' in the interior of the path; the
    # directory below this will determine the build parameters.  For
    # example, for target 'foo/bar/build/X86/arch/x86/blah.do' we
    # recognize that X86 specifies the configuration because it
    # follow 'build' in the build path.

    # The funky assignment to "[:]" is needed to replace the list contents
    # in place rather than reassign the symbol to a new list, which
    # doesn't work (obviously!).
    BUILD_TARGETS[:] = makePathListAbsolute(BUILD_TARGETS)

    # Generate a list of the unique build directories that the collected
    # targets reference.
    variant_paths = set(map(parse_build_path, BUILD_TARGETS))
    kconfig_action = None


########################################################################
#
# Set up various paths.
#
########################################################################

base_dir = Dir('#src').abspath
Export('base_dir')

# the ext directory should be on the #includes path
main.Append(CPPPATH=[Dir('ext')])

# Add shared top-level headers
main.Prepend(CPPPATH=Dir('include'))
if not GetOption('duplicate_sources'):
    main.Prepend(CPPPATH=Dir('src'))


########################################################################
#
# LLVM Configuration for optional SALAM builds
#
########################################################################

def _llvm_out(llvm_config_path, *args):
    """Executes llvm-config and returns the output as a list of strings."""
    try:
        command = [llvm_config_path] + list(args)
        return Split(readCommand(command))
    except (subprocess.CalledProcessError, SCons.Errors.UserError) as e:
        error(f"Command '{' '.join(command)}' failed:\n{e}")


SUPPORTED_LLVM_VERSIONS = {11, 12, 13, 14, 15, 16, 17, 18, 19, 20}


def _find_llvm_config(env):
    llvm_config = None

    candidate = environ.get("LLVM_CONFIG")
    if candidate:
        if isfile(candidate):
            llvm_config = candidate
        else:
            warning(
                f"LLVM_CONFIG is set to '{candidate}' but it's not a file."
            )

    if not llvm_config:
        llvm_config = env.WhereIs("llvm-config")

    if not llvm_config:
        search_paths = set(environ.get("PATH", "").split(os.pathsep))
        search_paths.update([
            "/usr/bin",
            "/usr/local/bin",
            "/opt/homebrew/opt/llvm/bin",
        ])

        candidates = []
        for path in filter(isdir, search_paths):
            for f in listdir(path):
                if not f.startswith("llvm-config-"):
                    continue
                try:
                    version = int(f.split('-')[-1].split('.')[0])
                    if version in SUPPORTED_LLVM_VERSIONS:
                        candidates.append((version, join(path, f)))
                except (ValueError, IndexError):
                    continue

        if candidates:
            llvm_config = sorted(candidates, reverse=True)[0][1]

    return llvm_config


def configure_llvm_for_salam(env):
    """Set LLVM compiler and linker flags for an optional SALAM build.

    Locate llvm-config through LLVM_CONFIG or executable discovery, append
    its flags and runtime library path to env, and remove redundant C99
    compatibility macros. Report a build error if llvm-config cannot be
    found or queried.
    """
    llvm_config = _find_llvm_config(env)

    if not llvm_config:
        error(
            "SALAM build requested (--with-salam), but no supported "
            "'llvm-config' executable was found.\n"
            f"Supported versions: {sorted(list(SUPPORTED_LLVM_VERSIONS))}\n"
            "Fix: Install a supported LLVM, ensure it's on PATH, "
            "or set the LLVM_CONFIG environment variable."
        )

    print(f"scons: Using LLVM config at '{llvm_config}' for SALAM")

    for flag_cmd in (
        [llvm_config, '--cppflags'],
        [llvm_config, '--ldflags'],
        [llvm_config, '--libs', 'all'],
        [llvm_config, '--system-libs'],
    ):
        env.ParseConfig(flag_cmd)

    # llvm-config also reports C99 compatibility macros that C++11 makes
    # unnecessary. Applied to the whole build, they redefine macros that
    # gem5 sources set themselves (src/gpu-compute does), and -Werror
    # turns that into a build failure.
    c99_macros = {
        '__STDC_CONSTANT_MACROS',
        '__STDC_FORMAT_MACROS',
        '__STDC_LIMIT_MACROS',
    }
    def _define_name(define):
        if isinstance(define, (list, tuple)):
            return define[0]
        return str(define).split('=', 1)[0]
    env['CPPDEFINES'] = [
        define for define in env.get('CPPDEFINES', [])
        if _define_name(define) not in c99_macros
    ]

    libdir = _llvm_out(llvm_config, '--libdir')
    env.Append(RPATH=libdir)

    env.Append(
        CPPDEFINES=['LLVM_DISABLE_ABI_BREAKING_CHECKS_ENFORCING=1']
    )

########################################################################
#
# Set command line options based on the configuration of the host and
# build settings.
#
########################################################################

# Initialize the Link-Time Optimization (LTO) flags
main['LTO_CCFLAGS'] = []
main['LTO_LINKFLAGS'] = []

# According to the readme, tcmalloc works best if the compiler doesn't
# assume that we're using the builtin malloc and friends. These flags
# are compiler-specific, so we need to set them after we detect which
# compiler we're using.
main['TCMALLOC_CCFLAGS'] = []

CC_version = readCommand([main['CC'], '--version'], exception=False)
CXX_version = readCommand([main['CXX'], '--version'], exception=False)

# A precompiled header can be specific to a particular compiler build.
main['CXX_VERSION_STRING'] = CXX_version
main['CC_CLANG'] = CC_version and CC_version.find('clang') >= 0
main['GCC'] = CXX_version and CXX_version.find('g++') >= 0 and \
              CXX_version.find('clang') < 0
main['CLANG'] = CXX_version and CXX_version.find('clang') >= 0
if main['GCC'] + main['CLANG'] > 1:
    error('Two compilers enabled at once?')

# Find the gem5 binary target architecture (usually host architecture). The
# "Target: <target>" is consistent accross gcc and clang at the time of
# writting this.
bin_target_arch = readCommand([main['CXX'], '--verbose'], exception=False)
main["BIN_TARGET_ARCH"] = (
    "x86_64"
    if bin_target_arch.find("Target: x86_64") != -1
    else "aarch64"
    if bin_target_arch.find("Target: aarch64") != -1
    else "unknown"
)

########################################################################
#
# Detect and configure external dependencies.
#
########################################################################

main['USE_PYTHON'] = not GetOption('without_python')

def config_embedded_python(env):
    # Find Python include and library directories for embedding the
    # interpreter. We rely on python-config to resolve the appropriate
    # includes and linker flags. If you want to link in an alternate version
    # of python, override the PYTHON_CONFIG variable.

    python_config = env.Detect(env['PYTHON_CONFIG'])
    if python_config is None:
        error("Can't find a suitable python-config, tried "
              f"{env['PYTHON_CONFIG']}")

    print(f"Info: Using Python config: {python_config}")

    cmd = [python_config, '--ldflags', '--includes']

    # Starting in Python 3.8 the --embed flag is required. Use it if supported.
    with gem5_scons.Configure(env) as conf:
        if conf.TryAction(f'@{python_config} --embed')[0]:
            cmd.append('--embed')

    def flag_filter(env, cmd_output, unique=True):
        # Since this function does not use the `unique` param, one should not
        # pass any value to this param.
        assert(unique==True)
        flags = cmd_output.split()
        prefixes = ('-l', '-L', '-I')
        is_useful = lambda x: any(x.startswith(prefix) for prefix in prefixes)
        useful_flags = list(filter(is_useful, flags))
        parsed_flags = env.ParseFlags(' '.join(useful_flags))
        env.MergeFlags(parsed_flags)
        # Keep CPPPATH for dependency scanning, but classify Python's
        # external headers as system headers for compiler diagnostics.
        env.AppendUnique(CCFLAGS=[
            ('-isystem', path) for path in parsed_flags['CPPPATH']
        ])

    env.ParseConfig(cmd, flag_filter)

    env.Prepend(CPPPATH=Dir('ext/pybind11/include/'))

    with gem5_scons.Configure(env) as conf:
        # verify that this stuff works
        if not conf.CheckHeader('Python.h', '<>'):
            error("Check failed for Python.h header.\n",
                  "Two possible reasons:\n"
                  "1. Python headers are not installed (You can install the "
                  "package python3-dev on Ubuntu or python3-devel on "
                  "Red Hat)\n"
                  "2. SCons is using a wrong C compiler. This can happen if "
                  "CC has the wrong value.\n"
                  f"CC = {env['CC']}")
        py_version = conf.CheckPythonLib()
        if not py_version:
            error("Can't find a working Python installation")

    # Found a working Python installation. Check if it meets minimum
    # requirements.
    ver_string = '.'.join(map(str, py_version))
    if py_version[0] < 3 or (py_version[0] == 3 and py_version[1] < 10):
        error('Embedded python library 3.10 or newer required, found '
              f'{ver_string}.')
    elif py_version[0] > 3:
        warning('Embedded python library too new. '
                f'Python 3 expected, found {ver_string}.')


########################################################################
#
# Define build environments for required variants.
#
########################################################################

# Shared across variant_paths because main.Clone() shares the StaticObject and
# SharedObject builders (and their emitter dicts) across cloned environments.
seen_cdb_targets = set()

for variant_path in variant_paths:
    # Make a copy of the build-root environment to use for this config.
    env = main.Clone()
    env['BUILDDIR'] = variant_path

    # Check all BUILD_TARGETS rather than only this variant_path: because
    # cloned environments share object builders, loading compilation_db for
    # only one variant would leave sibling variants missing the
    # __COMPILATIONDB_Entry builder on SCons < 4.11.
    if any(os.path.basename(t) == 'compile_commands.json'
           for t in BUILD_TARGETS):
        try:
            # compilation_db requires SCons 4.0+. FindTool() raises instead of
            # returning None when the tool module is missing (before calling
            # exists()), and different SCons versions raise different
            # exceptions.
            cdb_tool = SCons.Tool.FindTool(['compilation_db'], env)
        except (SConsEnvironmentError, SConsUserError):
            # Ignore a missing tool module on SCons < 4.0 (matching prior
            # behavior); compile_commands.json stays unregistered so SCons
            # reports that it does not know how to build the target.
            cdb_tool = None

        if cdb_tool:
            prev_emitters = [
                (builder, dict(builder.emitter))
                for builder in SCons.Tool.createObjBuilders(env)
            ]
            env.Tool(cdb_tool)
            # SCons's compilation_db emitter appends a new entry on every
            # StaticObject/SharedObject call, even for the same output node
            # (e.g. StaticLib and Gem5 sharing `gem5 lib`, or GTests sharing
            # `gem5 trace` and `gtest lib`). Wrap the emitter appended by
            # compilation_db to deduplicate by output path across SCons
            # 4.0-4.10 and 4.11+ (where make_emit_compilation_DB_entry was
            # removed).
            for builder, prev in prev_emitters:
                for suffix, emitter in builder.emitter.items():
                    if (emitter is prev.get(suffix) or
                            not isinstance(emitter, SCons.Builder.ListEmitter)
                            or not emitter):
                        continue
                    orig_emitter = emitter[-1]
                    if (getattr(orig_emitter, '__module__', None) !=
                            'SCons.Tool.compilation_db'):
                        continue

                    def emit_once(target, source, env, _orig=orig_emitter):
                        if target:
                            key = target[0].abspath
                            if key in seen_cdb_targets:
                                return target, source
                            seen_cdb_targets.add(key)
                        return _orig(target, source, env)

                    emitter[-1] = emit_once

            # Set after env.Tool() because compilation_db.generate() resets
            # COMPILATIONDB_USE_ABSPATH to False in SCons < 4.11.
            env['COMPILATIONDB_USE_ABSPATH'] = True

            cdb_path = f"{variant_path}/compile_commands.json"
            env.CompilationDatabase(cdb_path)

    gem5_build = os.path.join(variant_path, 'gem5.build')
    env['GEM5BUILD'] = gem5_build
    Execute(Mkdir(gem5_build))

    config_file = Dir(gem5_build).File('config')
    kconfig_file = Dir(gem5_build).File('Kconfig')
    gem5_kconfig_file = Dir('#src').File('Kconfig')

    env.SConsignFile(os.path.join(gem5_build, 'sconsign'))

    # Set up default C++ compiler flags
    if env['GCC'] or env['CLANG']:
        # As gcc and clang share many flags, do the common parts here
        env.Append(CCFLAGS=['-pipe'])
        env.Append(CCFLAGS=['-fno-strict-aliasing'])

        # Enable -Wall and -Wextra and then disable the few warnings that
        # we consistently violate
        env.Append(CCFLAGS=['-Wall', '-Wundef', '-Wextra',
                            '-Wno-sign-compare', '-Wno-unused-parameter'])

        # We always compile using C++20
        env.Append(CXXFLAGS=['-std=c++20'])
        # Left operand of volatile is deprecated in C++20 and then
        # de-deprecaetd. This skip is a workaround to avoid warning on
        # intermediate compiler versions. Ref:
        # https://cplusplus.github.io/CWG/issues/2654.html
        with gem5_scons.Configure(env) as conf:
            conf.CheckCxxFlag('-Wno-volatile')

        if sys.platform.startswith('freebsd'):
            env.Append(CCFLAGS=['-I/usr/local/include'])
            env.Append(CXXFLAGS=['-I/usr/local/include'])
            # On FreeBSD we need libthr.
            env.Append(LIBS=['thr'])

        with gem5_scons.Configure(env) as conf:
            conf.CheckLinkFlag('-Wl,--as-needed')

        want_libcxx = GetOption('with_libcxx')
        if want_libcxx:
            with gem5_scons.Configure(env) as conf:
                # Try using libc++ if it supports the <filesystem> library.
                code = '#include <filesystem>\nint main() { return 0; }'
                if (not conf.CheckCxxFlag('-stdlib=libc++') or
                    not conf.CheckLinkFlag('-stdlib=libc++', code=code)
                ):
                    error('Requested libc++ but it is not usable')

        linker = GetOption('linker')
        if linker:
            with gem5_scons.Configure(env) as conf:
                if not conf.CheckLinkFlag(f'-fuse-ld={linker}'):
                    # check mold support for gcc older than 12.1.0
                    if linker == 'mold' and \
                       (env['GCC'] and \
                           compareVersions(env['CXXVERSION'],
                                           "12.1.0") < 0) and \
                       ((isdir('/usr/libexec/mold') and \
                           conf.CheckLinkFlag('-B/usr/libexec/mold')) or \
                       (isdir('/usr/local/libexec/mold') and \
                           conf.CheckLinkFlag('-B/usr/local/libexec/mold'))):
                        pass # support mold
                    else:
                        error(f'Linker "{linker}" is not supported')
                if linker == 'gold' and not GetOption('with_lto'):
                    # Tell the gold linker to use threads. The gold linker
                    # segfaults if both threads and LTO are enabled.
                    conf.CheckLinkFlag('-Wl,--threads')
                    conf.CheckLinkFlag(
                            '-Wl,--thread-count=%d' % GetOption('num_jobs'))

        with gem5_scons.Configure(env) as conf:
            ld_optimize_memory_usage = GetOption('limit_ld_memory_usage')
            if ld_optimize_memory_usage:
                if conf.CheckLinkFlag('-Wl,--no-keep-memory'):
                    env.Append(LINKFLAGS=['-Wl,--no-keep-memory'])
                else:
                    error("Unable to use --no-keep-memory with the linker")

        debug_fission = GetOption('debug_fission')
        if debug_fission:
            with gem5_scons.Configure(env) as conf:
                if not conf.CheckCxxFlag(
                    '-gsplit-dwarf'
                ) or not conf.CheckLinkFlag('-gsplit-dwarf'):
                    error('Debug fission is not supported in the toolchain')

        gdb_index = GetOption('gdb_index')
        if gdb_index:
            with gem5_scons.Configure(env) as conf:
                if not conf.CheckCxxFlag(
                    '-ggnu-pubnames'
                ) or not conf.CheckLinkFlag('-Wl,--gdb-index'):
                    error('GDB index generation is not supported')

        # Treat warnings as errors but white list some warnings that we
        # want to allow (e.g., deprecation warnings).
        env.Append(CCFLAGS=['-Werror',
                            '-Wno-error=deprecated-declarations',
                            '-Wno-error=deprecated',
                           ])

    else:
        error('\n'.join((
              "Don't know what compiler options to use for your compiler.",
              "compiler: " + env['CXX'],
              "version: " + CXX_version.replace('\n', '<nl>') if
                    CXX_version else 'COMMAND NOT FOUND!',
              "If you're trying to use a compiler other than GCC",
              "or clang, there appears to be something wrong with your",
              "environment.",
              "",
              "If you are trying to use a compiler other than those listed",
              "above you will need to ease fix SConstruct and ",
              "src/SConscript to support that compiler.")))

    def compiler_major_version(version):
        return version.split(".")[0]

    # Clang versions before 17 require this extension to accept C23-style
    # attributes such as [[fallthrough]] in older C language modes.
    if env['CC_CLANG'] and \
            compareVersions(env['CCVERSION'], "17") < 0:
        env.Append(CFLAGS=['-fdouble-square-bracket-attributes'])

    if env['GCC']:
        gcc_min_version = "11"
        gcc_max_version = "16"
        gcc_version = env['CXXVERSION']
        gcc_major_version = compiler_major_version(gcc_version)
        if compareVersions(gcc_major_version, gcc_min_version) < 0 or \
              compareVersions(gcc_major_version, gcc_max_version) > 0:
            warning(
                f'Detected GCC version {gcc_version} is not officially '
                f'supported.\n'f'gem5 supports GCC major versions '
                f'{gcc_min_version} through {gcc_max_version}.\n'
            )

        # Workaround https://gcc.gnu.org/bugzilla/show_bug.cgi?id=105651
        if compareVersions(gcc_version, "13") < 0:
            env.Append(CXXFLAGS=['-Wno-restrict'])

        # Add the appropriate Link-Time Optimization (LTO) flags if
        # `--with-lto` is set.
        if GetOption('with_lto'):
            # g++ uses "make" to parallelize LTO. The program can be overriden
            # with the environment variable "MAKE", but we currently make no
            # attempt to plumb that variable through.
            parallelism = ''
            if env.Detect('make'):
                parallelism = '=%d' % GetOption('num_jobs')
            else:
                warning('"make" not found, link time optimization will be '
                        'single threaded.')

            for var in 'LTO_CCFLAGS', 'LTO_LINKFLAGS':
                # Use the same amount of jobs for LTO as scons.
                env[var] = ['-flto%s' % parallelism]

        env.Append(TCMALLOC_CCFLAGS=[
            '-fno-builtin-malloc', '-fno-builtin-calloc',
            '-fno-builtin-realloc', '-fno-builtin-free'])

    elif env['CLANG']:
        clang_min_version = "14"
        clang_max_version = "23"
        clang_version = env['CXXVERSION']
        clang_major_version = compiler_major_version(clang_version)
        if compareVersions(clang_major_version, clang_min_version) < 0 or \
              compareVersions(clang_major_version, clang_max_version) > 0:
            warning(
                f'Detected Clang version {clang_version} is not officially '
                f'supported.\n'f'gem5 supports Clang major versions '
                f'{clang_min_version} through {clang_max_version}.\n'
            )
        # Set the Link-Time Optimization (LTO) flags if enabled.
        if GetOption('with_lto'):
            for var in 'LTO_CCFLAGS', 'LTO_LINKFLAGS':
                env[var] = ['-flto']

        # clang has a few additional warnings that we disable.
        with gem5_scons.Configure(env) as conf:
            conf.CheckCxxFlag('-Wno-c99-designator')
            conf.CheckCxxFlag('-Wno-defaulted-function-deleted')

        env.Append(TCMALLOC_CCFLAGS=['-fno-builtin'])

        # On Mac OS X/Darwin we need to also use libc++ (part of XCode) as
        # opposed to libstdc++, as the later is dated.
        if not want_libcxx and sys.platform == "darwin":
            env.Append(CXXFLAGS=['-stdlib=libc++'])
            env.Append(LIBS=['c++'])
        if GetOption('gcov'):
            warning("Detected use of the Clang compiler with the --gcov "
                    "option. Gcov can't be used with Clang, so the --gcov "
                    "option will be ignored."
                    )

    if sys.platform == 'cygwin':
        # cygwin has some header file issues...
        env.Append(CCFLAGS=["-Wno-uninitialized"])


    if not GetOption('no_compress_debug'):
        with gem5_scons.Configure(env) as conf:
            if not conf.CheckCxxFlag('-gz'):
                warning("Can't enable object file debug section compression")
            if not conf.CheckLinkFlag('-gz'):
                warning("Can't enable executable debug section compression")

    if env['USE_PYTHON']:
        config_embedded_python(env)
        gem5py_env = env.Clone()
    else:
        gem5py_env = env.Clone()
        config_embedded_python(gem5py_env)

    if GetOption('no_omit_frame_pointer'):
        env.Append(CCFLAGS=['-fno-omit-frame-pointer'])

    # Add sanitizers flags
    sanitizers=[]
    if GetOption('with_ubsan'):
        sanitizers.append('undefined')
    if GetOption('with_asan'):
        # Available for gcc >= 5 or llvm >= 3.1 both a requirement
        # by the build system
        sanitizers.append('address')
        suppressions_file = Dir('util').File('lsan-suppressions').get_abspath()
        suppressions_opt = 'suppressions=%s' % suppressions_file
        suppressions_opts = ':'.join([suppressions_opt,
                                      'print_suppressions=0'])
        env['ENV']['LSAN_OPTIONS'] = suppressions_opts
        print()
        warning('To suppress false positive leaks, set the LSAN_OPTIONS '
                'environment variable to "%s" when running gem5' %
                suppressions_opts)
        warning('LSAN_OPTIONS=%s' % suppressions_opts)
        print()
    if GetOption('with_tsan'):
        if GetOption('with_asan'):
            error('Address Sanitizer and Thread Sanitizer cannot be used '
                  'together')
        sanitizers.append('thread')
    if sanitizers:
        sanitizers = ','.join(sanitizers)
        if env['GCC'] or env['CLANG']:
            if env['GCC']:
                libsan = []
                if GetOption('with_ubsan'):
                    libsan.append('-static-libubsan')
                if GetOption('with_asan'):
                    libsan.append('-static-libasan')
                if GetOption('with_tsan'):
                    libsan.append('-static-libtsan')
            else:
                libsan = ['-static-libsan']
            env.Append(CCFLAGS=['-fsanitize=%s' % sanitizers,
                                 '-fno-omit-frame-pointer'],
                       LINKFLAGS=['-fsanitize=%s' % sanitizers] + libsan)
            print(f"Info: Building gem5 with {sanitizers} sanitizer(s)")

            if main["BIN_TARGET_ARCH"] == "x86_64":
                # Sanitizers can enlarge binary size drammatically, north of
                # 2GB.  This can prevent successful linkage due to symbol
                # relocation outside from the 2GB region allocated by the small
                # x86_64 code model that is enabled by default (32-bit relative
                # offset limitation).  Switching to the medium model in x86_64
                # enables 64-bit relative offset for large objects (>64KB by
                # default) while sticking to 32-bit relative addressing for
                # code and smaller objects. Note this comes at a potential
                # performance cost so it should not be enabled in all cases.
                # This should still be a very happy medium for
                # non-perf-critical sanitized builds.
                env.Append(CCFLAGS='-mcmodel=medium')
                env.Append(LINKFLAGS='-mcmodel=medium')
            elif main["BIN_TARGET_ARCH"] == "aarch64":
                # aarch64 default code model is small but with different
                # constrains than for x86_64. With aarch64, the small code
                # model enables 4GB distance between symbols. This is
                # sufficient for the largest ALL/gem5.debug target with all
                # sanitizers enabled at the time of writting this. Note that
                # the next aarch64 code model is "large" which prevents dynamic
                # linkage so it should be avoided when possible.
                pass
            else:
                warning(
                    "Unknown code model options for your architecture. "
                    "Linkage might fail for larger binaries "
                    "(e.g., ALL/gem5.debug with sanitizers enabled)."
                )
        else:
            warning("Don't know how to enable %s sanitizer(s) for your "
                    "compiler." % sanitizers)

    # Bare minimum environment that only includes python
    gem5py_env.Append(CCFLAGS=['${GEM5PY_CCFLAGS_EXTRA}'])
    gem5py_env.Append(LINKFLAGS=['${GEM5PY_LINKFLAGS_EXTRA}'])

    if GetOption('gprof') and GetOption('pprof'):
        error('Only one type of profiling should be enabled at a time')
    if GetOption('gprof'):
        env.Append(CCFLAGS=['-g', '-pg'], LINKFLAGS=['-pg'])
    if GetOption('pprof'):
        env.Append(CCFLAGS=['-g'],
                LINKFLAGS=['-Wl,--no-as-needed', '-lprofiler',
                    '-Wl,--as-needed'])

    env['HAVE_PKG_CONFIG'] = env.Detect('pkg-config') == 'pkg-config'

    with gem5_scons.Configure(env) as conf:
        # On Solaris you need to use libsocket for socket ops
        if not conf.CheckLibWithHeader(
                [None, 'socket'], 'sys/socket.h', 'C++',
                call='accept(0,0,0);'):
           error("Can't find library with socket calls (e.g. accept()).")

        if not conf.CheckLibWithHeader('z', 'zlib.h', 'C++',
                                       call='zlibVersion();'):
            error('Did not find needed zlib compression library '
                  'and/or zlib.h header file.\n'
                  'Please install zlib and try again.')
        if not conf.CheckZlibVersion():
            error('zlib 1.2 or newer is required.')
        if not conf.CheckM4Version():
            error('GNU m4 1.4 or newer is required.')

        conf.env['HAVE_ZSTD'] = conf.CheckLibWithHeader(
            'zstd', 'zstd.h', 'C++', call='ZSTD_versionNumber();')

    if not GetOption('without_tcmalloc'):
        with gem5_scons.Configure(env) as conf:
            if conf.CheckLib('tcmalloc_minimal'):
                conf.env.Append(CCFLAGS=conf.env['TCMALLOC_CCFLAGS'])
            elif conf.CheckLib('tcmalloc'):
                conf.env.Append(CCFLAGS=conf.env['TCMALLOC_CCFLAGS'])
            else:
                warning("You can get a 12% performance improvement by "
                        "installing tcmalloc (libgoogle-perftools-dev package "
                        "on Ubuntu or RedHat).")

    if not GetOption('silent'):
        print("Building in", variant_path)

    # variant_dir is the tail component of build path, and is used to
    # determine the build parameters (e.g., 'X86')
    (build_root, variant_dir) = os.path.split(variant_path)

    ####################################################################
    #
    # Read and process SConsopts files. These can add new settings which
    # affect each variant directory independently.
    #
    ####################################################################

    # Register a callback to call after all SConsopts files have been read.
    after_sconsopts_callbacks = []
    def AfterSConsopts(cb):
        after_sconsopts_callbacks.append(cb)
    Export('AfterSConsopts')

    extras_file = os.path.join(gem5_build, 'extras')
    extras_var = Variables(extras_file, args=ARGUMENTS)

    extras_var.Add(('EXTRAS', 'Add extra directories to the compilation', ''))

    # Apply current settings for EXTRAS to env.
    extras_var.Update(env)

    # Parse EXTRAS variable to build list of all directories where we're
    # look for sources etc.  This list is exported as extras_dir_list.
    if env['EXTRAS']:
        extras_dir_list = makePathListAbsolute(env['EXTRAS'].split(':'))
    else:
        extras_dir_list = []

    Export('extras_dir_list')

    # Generate a Kconfig that will source the main gem5 one, and any in any
    # EXTRAS directories.
    kconfig_base_py = Dir('#build_tools').File('kconfig_base.py')
    kconfig_base_cmd_parts = [f'"{kconfig_base_py}" "{kconfig_file.abspath}"',
            f'"{gem5_kconfig_file.abspath}"']
    for ed in extras_dir_list:
        kconfig_base_cmd_parts.append(f'"{ed}"')
    kconfig_base_cmd = ' '.join(kconfig_base_cmd_parts)
    if env.Execute(kconfig_base_cmd) != 0:
        error("Failed to build base Kconfig file")

    # Variables which were determined with Configure.
    env['CONF'] = {}
    env['CONF']['HAVE_ZSTD'] = env['HAVE_ZSTD']

    # Walk the tree and execute all SConsopts scripts that wil add to the
    # above variables
    if GetOption('verbose'):
        print("Reading SConsopts")

    def trySConsopts(dir):
        sconsopts_path = os.path.join(dir, 'SConsopts')
        if not isfile(sconsopts_path):
            return
        if GetOption('verbose'):
            print("Reading", sconsopts_path)
        SConscript(sconsopts_path, exports={'main': env})

    ext_dir = Dir('#ext').abspath
    trySConsopts(Dir('#').abspath)
    for bdir in [ base_dir, ext_dir ] + extras_dir_list:
        if not isdir(bdir):
            error("Directory '%s' does not exist." % bdir)
        for root, dirs, files in os.walk(bdir):
            trySConsopts(root)

    # Call any callbacks which the SConsopts files registered.
    for cb in after_sconsopts_callbacks:
        cb()

    # Handle any requested kconfig action, then exit.
    if kconfig_action:
        if kconfig_action == 'defconfig':
            if len(kconfig_args) != 1:
                error('Usage: scons defconfig <build dir> <defconfig file>')
            defconfig_path = makePathAbsolute(kconfig_args[0])
            kconfig.defconfig(env, kconfig_file.abspath,
                    defconfig_path, config_file.abspath)
        elif kconfig_action == 'guiconfig':
            kconfig.guiconfig(env, kconfig_file.abspath, config_file.abspath,
                    variant_path)
        elif kconfig_action == 'listnewconfig':
            kconfig.listnewconfig(env, kconfig_file.abspath,
                    config_file.abspath)
        elif kconfig_action == 'menuconfig':
            kconfig.menuconfig(env, kconfig_file.abspath, config_file.abspath,
                    variant_path)
        elif kconfig_action == 'oldconfig':
            kconfig.oldconfig(env, kconfig_file.abspath, config_file.abspath)
        elif kconfig_action == 'olddefconfig':
            kconfig.olddefconfig(env, kconfig_file.abspath,
                    config_file.abspath)
        elif kconfig_action == 'savedefconfig':
            if len(kconfig_args) != 1:
                error('Usage: scons defconfig <build dir> <defconfig file>')
            defconfig_path = makePathAbsolute(kconfig_args[0])
            kconfig.savedefconfig(env, kconfig_file.abspath,
                    config_file.abspath, defconfig_path)
        elif kconfig_action == 'setconfig':
            kconfig.setconfig(env, kconfig_file.abspath, config_file.abspath,
                    ARGUMENTS)
        Exit(0)

    # If no config exists yet, see if we know how to make one?
    if not isfile(config_file.abspath):
        buildopts_file = Dir('#build_opts').File(variant_dir)
        if not isfile(buildopts_file.abspath):
            error('No config found, and no implicit config recognized')
        kconfig.defconfig(env, kconfig_file.abspath, buildopts_file.abspath,
                config_file.abspath)

    kconfig.update_env(env, kconfig_file.abspath, config_file.abspath)

    env['CONF']['WITH_SALAM'] = GetOption('with_salam')

    hw_config = GetOption('salam_hw_config')
    if hw_config and not GetOption('with_salam'):
        error('--salam-hw-config requires --with-salam: ' + hw_config)
    if env['CONF']['WITH_SALAM']:
        if not hw_config:
            hw_config = File(
                '#configs/SALAM/hw_profiles/default/salam-hw-config.yml'
            ).abspath
        else:
            hw_config = os.path.abspath(hw_config)
        env['SALAM_HW_CONFIG'] = hw_config
        if not env['CONF']['USE_ARM_ISA']:
            error("--with-salam currently requires an ARM build target.")
        configure_llvm_for_salam(env)

    # Do this after we save setting back, or else we'll tack on an
    # extra 'qdo' every time we run scons.
    if env['CONF']['BATCH']:
        env['CC']     = env['CONF']['BATCH_CMD'] + ' ' + env['CC']
        env['CXX']    = env['CONF']['BATCH_CMD'] + ' ' + env['CXX']
        env['AS']     = env['CONF']['BATCH_CMD'] + ' ' + env['AS']
        env['AR']     = env['CONF']['BATCH_CMD'] + ' ' + env['AR']
        env['RANLIB'] = env['CONF']['BATCH_CMD'] + ' ' + env['RANLIB']

    # Cache build files in the supplied directory.
    if env['CONF']['M5_BUILD_CACHE']:
        print('Using build cache located at', env['CONF']['M5_BUILD_CACHE'])
        CacheDir(env['CONF']['M5_BUILD_CACHE'])

    # Add coverage flags after the configuration checks and the
    # gem5py_env clone. Otherwise gem5py_m5 and gem5 can write
    # incompatible profiles for the same embedded Python modules.
    if env['GCC'] and GetOption('gcov'):
        env.Append(CCFLAGS=['-fprofile-arcs', '-ftest-coverage'],
                   LINKFLAGS=['-lgcov', '--coverage'])
        if main["BIN_TARGET_ARCH"] == "aarch64":
            warning('The --gcov option only works on X86 host systems. If '
                    'using an Arm system, the build will most likely fail '
                    'due to the code model being too small.'
                    )

    env.Append(CCFLAGS='$CCFLAGS_EXTRA')
    env.Append(LINKFLAGS='$LINKFLAGS_EXTRA')

    exports=['env', 'gem5py_env']

    variant_ext = os.path.join(variant_path, 'ext')
    for root, dirs, files in os.walk(ext_dir):
        if 'SConscript' in files:
            build_dir = os.path.relpath(root, ext_dir)
            SConscript(os.path.join(root, 'SConscript'),
                       variant_dir=os.path.join(variant_ext, build_dir),
                       exports=exports,
                       duplicate=GetOption('duplicate_sources'))

    # The src/SConscript file sets up the build rules in 'env' according
    # to the configured variables.  It returns a list of environments,
    # one for each variant build (debug, opt, etc.)
    SConscript('src/SConscript', variant_dir=variant_path, exports=exports,
               duplicate=GetOption('duplicate_sources'))

atexit.register(summarize_warnings)
