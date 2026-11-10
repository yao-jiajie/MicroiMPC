"""Reject incomplete, altered, or incompatible latency comparison evidence."""
from copy import deepcopy
import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/"tools"))
from profile_sequence_latency import metrics
from run_optimized_sequence import sha
from summarize_sequence_latency import summarize


class SequenceLatencySummaryTest(unittest.TestCase):
    def fixture(self, root):
        state = {"q": [0.]*6, "v": [.001]+[0.]*5, "a": [0.]*6}
        initial = deepcopy(state)
        trace, segments = [], []
        for index in range(17):
            beginning = deepcopy(state)
            first = len(trace)
            for _ in range(3):
                state["q"][0] += .000016
                trace.append({**deepcopy(state), "cycle":len(trace), "target_index":index, "jerk":[0.]*6,
                    "elapsed_ms": 17. if not trace else 10., "geometry_iterations":1, "qp_calls":1,
                    "qp_ipm_calls":1,"geometry_backtracks":0,"geometry_step_length":1.,"max_slack":0.,
                    "min_original_1ms_h_m":.002,"min_model_h_m":.001,"min_original_environment_1ms_h_m":.002,
                    "min_original_self_1ms_h_m":.01})
            segments.append({"index":index,"name":f"goal_{index}","start_cycle":first,"end_cycle":len(trace),
                             "initial_state":beginning,"final_state":deepcopy(state),"goal":state['q'].copy(),"reached":True})
        result={"trace":trace,"segments":segments,"all_reached":True,"failure":"","cycles":len(trace),
                "control_period_s":.016,"horizon":32,"initial_state":initial,"final_state":deepcopy(state),
                "settling":{"position_rad":.001,"velocity_rad_s":.002,"acceleration_rad_s2":.01,"consecutive_cycles":3}}
        report={"scope":"fixture","screening_prefix_targets":0,"target_count":17,"identity":{},"runs":[]}
        for name in ['baseline','selected']:
            path=root/(name+'.json');path.write_text(json.dumps(result))
            request={"output_json":str(path),"horizon":32,"safe_distance_m":.03,
                     "targets":[{"position":s['goal']}for s in segments],"backtracking_steps":int(name=='selected')}
            req=path.with_name(path.stem+'_request.json');req.write_text(json.dumps(request))
            report['runs'].append({'variant':name,'repeat':0,'result_file':str(path),'result_sha256':sha(path),
                'request_sha256':sha(req),'effective_options':{'backtracking_steps':request['backtracking_steps']},**metrics(result)})
        path=root/'summary.json';path.write_text(json.dumps(report))
        return path,report

    def test_pools_all_cycles_and_rejects_missing_baseline(self):
        with tempfile.TemporaryDirectory() as directory:
            path,report=self.fixture(Path(directory))
            pooled=summarize(path,'selected')['pooled']['selected']
            self.assertEqual(pooled['cycles'],51)
            self.assertEqual(pooled['above_16ms'],1)
            self.assertEqual(pooled['maximum_ms'],17.)
            report['runs']=report['runs'][1:];path.write_text(json.dumps(report))
            with self.assertRaisesRegex(ValueError,'missing or duplicated'):
                summarize(path,'selected')

    def test_rejects_changed_result_or_geometry_even_with_updated_hash(self):
        with tempfile.TemporaryDirectory() as directory:
            path,report=self.fixture(Path(directory))
            result=Path(report['runs'][1]['result_file']);result.write_text('{}')
            with self.assertRaisesRegex(ValueError,'result hash'):
                summarize(path,'selected')
            path,report=self.fixture(Path(directory))
            row=report['runs'][1];req=Path(row['result_file']).with_name('selected_request.json')
            data=json.loads(req.read_text());data['safe_distance_m']=.02;req.write_text(json.dumps(data))
            row['request_sha256']=sha(req);path.write_text(json.dumps(report))
            with self.assertRaisesRegex(ValueError,'workload/geometry'):
                summarize(path,'selected')

    def test_rejects_failed_and_prefix_only_measurements(self):
        with tempfile.TemporaryDirectory() as directory:
            path,report=self.fixture(Path(directory))
            report['screening_prefix_targets']=5;path.write_text(json.dumps(report))
            with self.assertRaisesRegex(ValueError,'complete 17-target'):
                summarize(path,'selected')
            path,report=self.fixture(Path(directory))
            row=report['runs'][1];result=Path(row['result_file']);data=json.loads(result.read_text())
            data.update(all_reached=False,failure='geometry rejected');result.write_text(json.dumps(data))
            row.update(result_sha256=sha(result),**metrics(data));path.write_text(json.dumps(report))
            with self.assertRaisesRegex(ValueError,'failed or incomplete'):
                summarize(path,'selected')


if __name__=='__main__':unittest.main()
