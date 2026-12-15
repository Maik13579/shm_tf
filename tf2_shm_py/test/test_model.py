# SPDX-License-Identifier: Apache-2.0
"""Exercise the optional model binding against the real shared graph."""

from pathlib import Path
from tempfile import TemporaryDirectory
import time
import unittest

from tf2_shm import Buffer, GraphWriter
from tf2_shm_model import Model


class ModelTest(unittest.TestCase):
    def test_programmatic_model(self):
        opts = {'domain_id': 0, 'shm_namespace': f'python_model_{time.monotonic_ns()}'}
        model = Model()
        model.add('base', 'sensor', (1, 2, 3), (0, 0, 0, 1))
        with self.assertRaises(ValueError):
            model.add('sensor', 'base', (0, 0, 0), (0, 0, 0, 1))
        self.assertEqual(len(model), 1)
        self.assertEqual(model.transforms[0].translation, (1, 2, 3))
        with GraphWriter(**opts) as writer, Buffer(**opts) as reader:
            model.apply(writer)
            model.apply(writer)
            self.assertTrue(reader.can_transform('base', 'sensor', 123))
        with self.assertRaises(RuntimeError):
            model.apply(writer)

    def test_load_and_merge(self):
        with TemporaryDirectory() as directory:
            paths = []
            for fmt in ('yml', 'json'):
                if not Model.supports(fmt):
                    continue
                text = '{"static_transforms":[{"parent":"base","child":"' + fmt + '"}]}'
                path = Path(directory) / f'part.{fmt}'
                path.write_text(text, encoding='utf-8')
                self.assertEqual(len(Model.from_file(str(path))), 1)
                paths.append(str(path))
            model = Model.from_files(paths, frame_prefix='r/')
            self.assertEqual(len(model), len(paths))
            self.assertTrue(all(t.parent == 'r/base' for t in model.transforms))
            if Model.supports('urdf'):
                robot = Model.from_string(
                    '<robot name="r"><link name="base"/><link name="tool"/>'
                    '<joint name="j" type="fixed"><parent link="base"/>'
                    '<child link="tool"/></joint></robot>', 'urdf', frame_prefix='r/')
                model.merge(robot)
                self.assertEqual(model.transforms[-1].child, 'r/tool')
                model.merge(robot)
                self.assertEqual(len(model), len(paths) + 1)
                model.add('r/base', 'r/tool', (0, 0, 0.5), (0, 0, 0, 1))
                self.assertEqual(model.transforms[-1].translation, (0, 0, 0.5))
                self.assertEqual(len(model), len(paths) + 1)


if __name__ == '__main__':
    unittest.main()
