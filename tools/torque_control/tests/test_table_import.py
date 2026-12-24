import csv
import importlib.util
import tempfile
import unittest
from pathlib import Path

spec = importlib.util.spec_from_file_location('table_import', Path(__file__).parents[1]/'tools/csv_to_header.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)

class CalibrationImportTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.csv = Path(self.temp.name)/'measurements.csv'
        self.header = Path(self.temp.name)/'MeasuredVanes.h'
        self.rows = [[v,t,a,t*a*.002] for v in range(1,5) for t in [8,14.2] for a in [-10,0,10]]

    def write(self):
        with self.csv.open('w', newline='') as f:
            w=csv.writer(f)
            w.writerow(['vane','thrust_N','angle_deg','force_N'])
            w.writerows(self.rows)

    def test_valid_grid(self):
        self.write()
        module.convert(self.csv,self.header)
        text=self.header.read_text()
        self.assertIn('Method::Lookup',text)
        self.assertIn('m.table[3].angleCount=3',text)

    def test_duplicate(self):
        self.rows.append(self.rows[0]);self.write()
        with self.assertRaisesRegex(ValueError,'Duplicate'):module.convert(self.csv,self.header)

    def test_missing_point(self):
        del self.rows[1];self.write()
        with self.assertRaisesRegex(ValueError,'incomplete'):module.convert(self.csv,self.header)

    def test_stall_or_wrong_sign(self):
        self.rows[2][-1]=-1;self.write()
        with self.assertRaisesRegex(ValueError,'monotonically'):module.convert(self.csv,self.header)

    def test_nan(self):
        self.rows[0][-1]=float('nan');self.write()
        with self.assertRaisesRegex(ValueError,'non-finite'):module.convert(self.csv,self.header)

if __name__=='__main__':unittest.main()
