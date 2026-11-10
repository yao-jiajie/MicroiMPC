import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'tools'))
import tile_bspline_controls as tile


class TiledControlsTest(unittest.TestCase):
    def test_uneven_domain_and_payload_tampering(self):
        import numpy as np
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);data=root/'controls.float64.bin'
            values=np.linspace(-.03,.2,11*13*9,dtype='<f8').reshape(9,13,11)
            values[0,0,0]=-0.;values.tofile(data)
            source=root/'field.json'
            source.write_text(json.dumps({'dtype':'float64','complete':True,'interpolation_correction_m':0,
                'control_lower':[-7,-5,-4],'control_upper_exclusive':[4,8,5],
                'data_file':data.name,'data_sha256':tile.sha(data),'cap_m':.2}))
            meta=tile.prepare(source,root/'tiled')
            path=root/'tiled/tiled_controls.json'
            self.assertEqual(tile.verify(path,source),meta)
            packed=np.memmap(path.parent/meta['data_file'],dtype='<f8',mode='r',shape=(2,2,2,8,8,8))
            for z in range(9):
                for y in range(13):
                    for x in range(11):
                        self.assertEqual(packed[z//8,y//8,x//8,z%8,y%8,x%8].view('<u8'),values[z,y,x].view('<u8'))
            with self.assertRaisesRegex(ValueError,'another source'):tile.verify(path,root/'other.json')
            with (path.parent/meta['data_file']).open('r+b') as f:f.write(b'badvalue')
            with self.assertRaisesRegex(ValueError,'payload'):tile.verify(path,source)


if __name__=='__main__':unittest.main()
