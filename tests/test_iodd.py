import os, unittest
from robotics_app.iodd import IODD

ROOT = os.path.dirname(os.path.dirname(__file__))
IODD_PATH = os.path.join(ROOT, 'config', 'TwoGrip-TG200-IODD1.1.xml')

class TestTG200IODD(unittest.TestCase):
    def setUp(self): self.iodd = IODD(IODD_PATH)
    def test_dynamic_bit_mapping(self):
        self.assertEqual(self.iodd.inputs['Part Gripped'].bit_offset, 0)
        self.assertEqual(self.iodd.inputs['Gripper Fully Open'].bit_offset, 1)
        self.assertEqual(self.iodd.inputs['Gripper Fully Closed'].bit_offset, 2)
        self.assertEqual(self.iodd.outputs['Command: Close Gripper'].bit_offset, 0)
        self.assertEqual(self.iodd.outputs['Command: Open Gripper'].bit_offset, 1)
    def test_parameter_rights_and_default(self):
        self.assertEqual(self.iodd.parameters['Gripping Force (%)'].index, 64)
        self.assertEqual(self.iodd.parameters['Gripping Force (%)'].default, 50)
        self.assertEqual(self.iodd.parameters['Total Grip Cycles'].index, 65)
        with self.assertRaises(PermissionError): self.iodd.validate_write('Total Grip Cycles', 7)
    def test_conflicting_commands_rejected(self):
        with self.assertRaises(ValueError): self.iodd.validate_commands(True, True)
        self.assertEqual(self.iodd.validate_commands(True, False), 'closed')
        self.assertEqual(self.iodd.validate_commands(False, True), 'open')
    def test_encode_decode(self):
        raw = self.iodd.encode_bits({'Part Gripped': True, 'Gripper Fully Closed': True}, self.iodd.inputs)
        self.assertEqual(raw, 5)
        self.assertTrue(self.iodd.decode_bits(raw, self.iodd.inputs)['Part Gripped'])

if __name__ == '__main__': unittest.main()
