"""Streaming correctness: a partial disk write cannot lose or duplicate live data."""
from pathlib import Path
import sys
import tempfile
import unittest
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/dual_arm_mujoco/planner'))
from realtime_plot import CsvTail,SampleBuffer,live_columns
from run_retention import prune_old_runs

class LiveStreamTests(unittest.TestCase):
    def test_wait_for_partial_header_and_partial_row(self):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'live.csv';tail=CsvTail(path)
            self.assertEqual(len(tail.poll()),0)
            columns=live_columns();header=columns[:2]+['phase']+columns[2:]
            text=','.join(header)+'\n'
            path.write_text(text[:20]);self.assertEqual(len(tail.poll()),0)
            with path.open('a') as f:f.write(text[20:]+','.join(['0','1','moving']+['2']*(len(columns)-2)))
            self.assertEqual(len(tail.poll()),0)
            with path.open('a') as f:f.write('\n')
            values=tail.poll();self.assertEqual(values.shape,(1,len(columns)))
            self.assertEqual(tail.phase,'moving');self.assertEqual(tail.rows,1)
            self.assertEqual(len(tail.poll()),0)
            self.assertEqual(tail.rows,1);tail.close()

    def test_ring_buffer_keeps_order_and_window_after_wrap(self):
        buffer=SampleBuffer(['time','value'],capacity=4)
        buffer.append(np.array([[0,10],[1,11],[2,12]]))
        buffer.append(np.array([[3,13],[4,14],[5,15]]))
        np.testing.assert_array_equal(buffer.view(None)[:,0],[2,3,4,5])
        np.testing.assert_array_equal(buffer.view(1)[:,0],[4,5])

    def test_cleanup_confined_to_outputs_and_keeps_latest_and_source(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);run=root/'reports/assembly/new';run.mkdir(parents=True)
            (run/'report.json').write_text('{}');old=run.parent/'old';old.mkdir();(old/'data').write_text('old')
            legacy=root/'reports/old_project';legacy.mkdir()
            source=root/'src';source.mkdir();(source/'keep.cpp').write_text('code')
            build=root/'log/build_new';build.mkdir(parents=True)
            (root/'log/latest_build').symlink_to('build_new');(root/'log/old.log').write_text('old')
            prune_old_runs(run)
            self.assertTrue((source/'keep.cpp').exists());self.assertTrue(build.exists())
            self.assertFalse(old.exists());self.assertFalse(legacy.exists())
            self.assertEqual((run.parent/'latest').resolve(),run)
            with self.assertRaises(ValueError):prune_old_runs(source)

if __name__=='__main__':unittest.main()
