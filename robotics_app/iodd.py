"""Small, namespace-aware IODD 1.1 reader for the TG-200 assessment device."""
from dataclasses import dataclass
import xml.etree.ElementTree as ET

@dataclass(frozen=True)
class Signal:
    name: str
    bit_offset: int

@dataclass(frozen=True)
class Parameter:
    name: str
    index: int
    access: str
    default: int | None
    bit_length: int

class IODD:
    def __init__(self, path: str):
        self.tree = ET.parse(path)
        self.root = self.tree.getroot()
        self.ns = {'i': self.root.tag.split('}')[0].strip('{')}
        self.texts = {e.attrib['id']: e.attrib.get('value', '') for e in self.root.findall('.//i:ExternalTextCollection/i:PrimaryLanguage/i:Text', self.ns)}
        self.inputs = self._signals('.//i:ProcessDataIn/i:Datatype/i:RecordItem')
        self.outputs = self._signals('.//i:ProcessDataOut/i:Datatype/i:RecordItem')
        self.parameters = {}
        for v in self.root.findall('.//i:VariableCollection/i:Variable', self.ns):
            name_el = v.find('i:Name', self.ns)
            text_id = name_el.attrib.get('textId', '') if name_el is not None else ''
            dt = v.find('i:Datatype', self.ns)
            self.parameters[self.texts.get(text_id, v.attrib['id'])] = Parameter(
                self.texts.get(text_id, v.attrib['id']), int(v.attrib['index']),
                v.attrib.get('accessRights', 'ro'),
                int(v.attrib['defaultValue']) if 'defaultValue' in v.attrib else None,
                int(dt.attrib.get('bitLength', '0')) if dt is not None else 0)

    def _signals(self, xpath):
        found = {}
        for item in self.root.findall(xpath, self.ns):
            name_el = item.find('i:Name', self.ns)
            text_id = name_el.attrib.get('textId', '') if name_el is not None else ''
            name = self.texts.get(text_id, text_id)
            found[name] = Signal(name, int(item.attrib['bitOffset']))
        return found

    @staticmethod
    def encode_bits(values, signals):
        result = 0
        for name, signal in signals.items():
            if bool(values.get(name, False)):
                result |= 1 << signal.bit_offset
        return result

    @staticmethod
    def decode_bits(value, signals):
        return {name: bool(int(value) & (1 << signal.bit_offset)) for name, signal in signals.items()}

    @staticmethod
    def validate_commands(close_command, open_command):
        if bool(close_command) and bool(open_command):
            raise ValueError('conflicting open/close commands')
        return 'closed' if close_command else ('open' if open_command else None)

    def validate_write(self, name, value):
        p = self.parameters.get(name)
        if p is None:
            raise KeyError(f'Unknown IODD parameter: {name}')
        if p.access.lower() == 'ro':
            raise PermissionError(f'{name} is read-only (index {p.index})')
        if not isinstance(value, int) or isinstance(value, bool):
            raise ValueError('Parameter value must be an integer')
        if value < 0 or (p.bit_length and value >= 2 ** p.bit_length):
            raise ValueError(f'{name} must fit in {p.bit_length} bits')
        return p
