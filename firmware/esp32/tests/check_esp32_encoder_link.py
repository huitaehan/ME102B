"""Compile/link both real sketches with an installed ESP32 SDK and cached core.

No Arduino upload command is run. All outputs go into an isolated temporary
directory; the IDE's existing core objects and source files are read-only inputs.
Optional regression check recreates the old inline-IRAM header in that temp dir.
"""
import argparse
from pathlib import Path
import subprocess
import tempfile


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--platform',type=Path,required=True)
    parser.add_argument('--sdk',type=Path,required=True)
    parser.add_argument('--toolchain',type=Path,required=True)
    parser.add_argument('--core-objects',type=Path,required=True)
    parser.add_argument('--reproduce-inline-bug',action='store_true')
    args=parser.parse_args()
    repo=Path(__file__).resolve().parents[3]
    cxx=args.toolchain/'xtensa-esp32-elf-g++.exe'
    ar=args.toolchain/'xtensa-esp32-elf-ar.exe'
    objects=sorted(args.core_objects.rglob('*.o'))
    if not objects:
        raise RuntimeError('No cached Arduino core objects found')
    a=repo/'firmware/esp32/FireTurret/MixedEncoders.h'
    b=repo/'firmware/esp32/WheelEncoderTest/MixedEncoders.h'
    if a.read_bytes()!=b.read_bytes():
        raise RuntimeError('Standalone encoder headers differ')
    with tempfile.TemporaryDirectory(prefix='codex_esp32_link_') as directory:
        output=Path(directory)
        def run(command, expected_failure=False):
            result=subprocess.run([str(v) for v in command],cwd=output,
                                  stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
            if expected_failure:
                if not result.returncode or 'dangerous relocation' not in result.stdout:
                    raise RuntimeError('Expected inline-IRAM relocation was not reproduced:\n'+result.stdout)
            elif result.returncode:
                raise RuntimeError(result.stdout)
        archive=output/'core.a'
        response=output/'core_objects.rsp'
        response.write_text('\n'.join('"'+p.as_posix()+'"' for p in objects),encoding='utf-8')
        run([ar,'rcs',archive,'@'+response.as_posix()])
        compile_flags=['-c','@'+str(args.sdk/'flags/cpp_flags'),'-Os',
                       '-DF_CPU=240000000L','-DARDUINO=10819','-DARDUINO_ARCH_ESP32',
                       '-DARDUINO_ADAFRUIT_FEATHER_ESP32_V2','-DESP32=ESP32',
                       '-DARDUINO_BOARD="ADAFRUIT_FEATHER_ESP32_V2"',
                       '-DARDUINO_VARIANT="adafruit_feather_esp32_v2"',
                       '-DARDUINO_PARTITION_default_8MB','-DCORE_DEBUG_LEVEL=0',
                       '-DBOARD_HAS_PSRAM','-DARDUINO_RUNNING_CORE=1',
                       '-DARDUINO_EVENT_RUNNING_CORE=1','-DARDUINO_USB_CDC_ON_BOOT=0',
                       '@'+str(args.sdk/'flags/defines'),'-iprefix',
                       (args.sdk/'include').as_posix()+'/', '@'+str(args.sdk/'flags/includes'),
                       '-I'+str(args.sdk/'dio_qspi/include'),
                       '-I'+str(args.platform/'cores/esp32'),
                       '-I'+str(args.platform/'variants/adafruit_feather_esp32_v2')]
        link_flags=['-L'+str(args.sdk/'lib'),'-L'+str(args.sdk/'ld'),
                    '-L'+str(args.sdk/'dio_qspi'),'-Wl,--wrap=esp_panic_handler',
                    '-Wl,--wrap=esp_bt_mem_release','-Wl,--wrap=esp_bt_controller_mem_release',
                    '@'+str(args.sdk/'flags/ld_flags'),'@'+str(args.sdk/'flags/ld_scripts')]
        for name in ('WheelEncoderTest','FireTurret','InlineRegression'):
            if name=='InlineRegression' and not args.reproduce_inline_bug:
                continue
            sketch='WheelEncoderTest' if name=='InlineRegression' else name
            folder=repo/'firmware/esp32'/sketch
            source=output/(name+'.cpp')
            text=(folder/(sketch+'.ino')).read_text(encoding='utf-8')
            if name=='InlineRegression':
                old=a.read_text(encoding='utf-8').replace('static uint8_t IRAM_ATTR','inline uint8_t IRAM_ATTR')
                old=old.replace('static void IRAM_ATTR','inline void IRAM_ATTR')
                (output/'OldMixedEncoders.h').write_text(old,encoding='utf-8')
                text=text.replace('#include "MixedEncoders.h"','#include "OldMixedEncoders.h"')
            # Arduino IDE normally supplies these forward declarations.
            source.write_text('#include <Arduino.h>\nbool targetVisible();\nbool targetInRange();\nvoid aimAt(float);\n'+text,
                              encoding='utf-8')
            obj=output/(name+'.o')
            run([cxx,*compile_flags,'-I'+str(folder),source,'-o',obj])
            run([cxx,*link_flags,'-Wl,--start-group',obj,archive,
                 '@'+str(args.sdk/'flags/ld_libs'),'-Wl,--end-group','-Wl,-EL',
                 '-o',output/(name+'.elf')],expected_failure=name=='InlineRegression')
            print(('PASS: reproduced old inline-IRAM link failure' if name=='InlineRegression' else
                   'PASS: ESP32 compile and ELF link: '+name),flush=True)


if __name__=='__main__':
    main()
