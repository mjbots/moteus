#!/usr/bin/python3 -B

# Copyright 2023 mjbots Robotic Systems, LLC.  info@mjbots.com
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import argparse
import enum
import math
import os
import struct
import sys

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(SCRIPT_DIR, '..', 'lib', 'python'))  # for moteus
import moteus

class Command(enum.IntEnum):
    WRITE_REGISTERS = 0x00
    READ_REGISTERS = 0x10
    REPLY = 0x20
    WRITE_ERROR = 0x30
    READ_ERROR = 0x31
    STREAM_CLIENT_TO_SERVER = 0x40
    STREAM_SERVER_TO_CLIENT = 0x41
    STREAM_CLIENT_POLL_SERVER = 0x42
    STREAM_SERVER_TO_CLIENT_FLOW = 0x43
    STREAM_CLIENT_POLL_SERVER_FLOW = 0x44
    NOP = 0x50

class Type(enum.IntEnum):
    INT8 = 0
    INT16 = 1
    INT32 = 2
    F32 = 3

class Stream:
    def __init__(self, data):
        self.data = data

    def remaining(self):
        return len(self.data)

    def _read_byte(self):
        result, self.data = self.data[0:1], self.data[1:]
        return result[0]

    def _read_value(self, size):
        result, self.data = self.data[0:size], self.data[size:]
        return result

    def read_struct(self, fmt):
        s = struct.Struct(fmt)
        data = self._read_value(s.size)
        return data, s.unpack(data)[0]

    def read_int8(self):
        return self.read_struct('<b')

    def read_int16(self):
        return self.read_struct('<h')

    def read_int32(self):
        return self.read_struct('<i')

    def read_f32(self):
        return self.read_struct('<f')

    def read_varuint(self):
        result_number = 0
        result_data = bytes([])
        shift = 0
        for i in range(5):
            this_byte = self._read_byte()
            result_data = result_data + bytes([this_byte])
            result_number |= (this_byte & 0x7f) << shift
            shift += 7

            if (this_byte & 0x80) == 0:
                return result_data, result_number

        raise RuntimeError(f'Invalid varuint {result_data.hex()}')

    def read_type(self, typecode):
        if typecode == int(Type.INT8):
            return self.read_int8()
        elif typecode == int(Type.INT16):
            return self.read_int16()
        elif typecode == int(Type.INT32):
            return self.read_int32()
        elif typecode == int(Type.F32):
            return self.read_f32()
        raise RuntimeError(f'Unknown type: {typecode}')


def format_reg(reg):
    try:
        typedreg = moteus.Register(reg)
        return f'0x{reg:03x}({typedreg.name})'
    except (TypeError, ValueError):
        # ValueError: register number not in the moteus.Register enum
        # (e.g. a WRITE_ERROR/READ_ERROR reporting an unknown
        # register, or a capture from a newer firmware).
        return f'0x{reg:03x}'

def format_value(reg, typecode, value):
    if reg == 0:
        try:
            return f'{value}({moteus.Mode(value).name})'
        except ValueError:
            return f'{value}'
        except TypeError:
            return f'{value}'

    if typecode == Type.F32 and not math.isfinite(value):
        return f'{value}'

    scaled = moteus.scale_register(reg, typecode, value)

    # Registers without any scaling are returned as integers.
    if not isinstance(scaled, float):
        return f'{value}'

    if math.isnan(scaled):
        return f'{value} (NaN)'

    # Most floating point values are already in their final units.
    if typecode == Type.F32 and scaled == value:
        return f'{value}'

    return f'{value} ({scaled})'


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('hexcan', nargs='*',
                        help='Hex encoded CAN frame')
    args = parser.parse_args()

    stream = Stream(bytes.fromhex(''.join(args.hexcan)))

    while stream.remaining():
        data, cmd = stream.read_int8()

        print(f'{data.hex()} - ', end='')
        upper = cmd & 0xf0
        maybe_type = (cmd & 0b00001100) >> 2
        maybe_num = cmd & 0b00000011

        if upper == int(Command.READ_REGISTERS):
            print(f'READ_REGISTERS - {Type(maybe_type).name} ', end='')
            if maybe_num > 0:
                length = maybe_num
                print(f'{length} registers')
            else:
                length_data, length = stream.read_varuint()
                print(f'\n {length_data.hex()} - {length} registers')
            start_reg_data, start_reg = stream.read_varuint()
            print(f'  {start_reg_data.hex()} - Starting at reg {format_reg(start_reg)}')
        elif (upper == int(Command.WRITE_REGISTERS) or
              upper == int(Command.REPLY)):
            print(f'{Command(upper).name} - {str(Type(maybe_type))} ', end='')
            if maybe_num > 0:
                length = maybe_num
                print(f'{length} registers')
            else:
                length_data, length = stream.read_varuint()
                print(f'\n {length_data.hex()} - {length} registers')

            start_reg_data, start_reg = stream.read_varuint()
            print(f'  {start_reg_data.hex()} - Starting at reg {format_reg(start_reg)}')

            cur_reg = start_reg
            for i in range(length):
                data, value = stream.read_type(maybe_type)
                print(f'   {data.hex()} - Reg {format_reg(cur_reg)} = {format_value(cur_reg, maybe_type, value)}')
                cur_reg += 1
        elif (cmd == Command.READ_ERROR or
              cmd == Command.WRITE_ERROR):
            print(f'{Command(cmd).name}')
            data, value = stream.read_varuint()
            print(f'  {data.hex()} - register {format_reg(value)}')
            data, value = stream.read_varuint()
            print(f'  {data.hex()} - error {value}')
        elif (cmd == Command.STREAM_CLIENT_TO_SERVER or
              cmd == Command.STREAM_SERVER_TO_CLIENT):
            print(f'{Command(cmd).name}')
            channel_data, channel = stream.read_varuint()
            print(f'  {channel_data.hex()} - channel {channel}')
            nbytes_data, nbytes = stream.read_varuint()
            print(f'  {nbytes_data.hex()} - {nbytes} bytes')
            data = stream._read_value(nbytes)
            print(f'  {data.hex()} - {data}')
        elif cmd == Command.STREAM_CLIENT_POLL_SERVER:
            print(f'{Command(cmd).name}')
            channel_data, channel = stream.read_varuint()
            print(f'  {channel_data.hex()} - channel {channel}')
            nbytes_data, nbytes = stream.read_varuint()
            print(f'  {nbytes_data.hex()} - at most {nbytes} bytes')
        elif cmd == Command.STREAM_SERVER_TO_CLIENT_FLOW:
            print(f'{Command(cmd).name}')
            channel_data, channel = stream.read_varuint()
            print(f'  {channel_data.hex()} - channel {channel}')
            pkt_data, pkt = stream.read_int8()
            print(f'  {pkt_data.hex()} - packet_number {pkt & 0xff}')
            nbytes_data, nbytes = stream.read_varuint()
            print(f'  {nbytes_data.hex()} - {nbytes} bytes')
            data = stream._read_value(nbytes)
            print(f'  {data.hex()} - {data}')
        elif cmd == Command.STREAM_CLIENT_POLL_SERVER_FLOW:
            print(f'{Command(cmd).name}')
            channel_data, channel = stream.read_varuint()
            print(f'  {channel_data.hex()} - channel {channel}')
            pkt_data, pkt = stream.read_int8()
            print(f'  {pkt_data.hex()} - packet_number {pkt & 0xff}')
            nbytes_data, nbytes = stream.read_varuint()
            print(f'  {nbytes_data.hex()} - at most {nbytes} bytes')
        elif cmd == Command.NOP:
            print(f'{Command(cmd).name}')
        else:
            print(f'UNKNOWN')


if __name__ == '__main__':
    main()
