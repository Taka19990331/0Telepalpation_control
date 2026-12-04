"""Run required mathematical and real-data tests with python -m estimation.test_estimator."""
import time
import unittest
import numpy as np
from scipy.signal import cont2discrete
from .estimator import estimate, estimate_kernel, q_matrices, dz
from .parameters import initial
from .dataset import DT, load, at_lep
from .evaluate import discrete_response, metrics

class EstimatorTests(unittest.TestCase):
    def test_multidataset_equal_weight_and_state_reset(self):
        from .optimize import dataset_losses
        from .dataset import load_split
        split, datasets = load_split('train_v2')
        self.assertEqual(len(split['train']), 2)
        self.assertTrue(set(split['train']).isdisjoint(split['validation']))
        # Unequal lengths and constant torques: independently initialized Q gives
        # MSE=1 and 9; dataset weighting gives 5, sample weighting would give 7.
        def sequence(n, torque):
            return dict(q=np.zeros(n), dq=np.zeros(n), tau_fb=np.full(n, torque),
                tau_true_filt=np.zeros(n-1), interp_index=np.arange(n-1),
                interp_weight=np.zeros(n-1), t_motor=np.arange(n)*DT)
        data = {'one': sequence(11, 1.), 'two': sequence(31, 3.)}
        for order in (1, 2):
            p = initial(order)
            p['delta_tau'] = 0.
            losses = dataset_losses(data, p, order)
            np.testing.assert_allclose(list(losses.values()), [1., 9.], atol=1e-12)
            self.assertAlmostEqual(np.mean(list(losses.values())), 5.)
            reverse = dataset_losses(dict(reversed(list(data.items()))), p, order)
            self.assertEqual(losses, reverse)

    def test_causality_and_origin(self):
        t = np.arange(3000)*DT
        q = .2*np.sin(7*t)
        dq = 1.4*np.cos(7*t)
        torque = .3*np.sin(3*t)
        for order in (1, 2):
            p = initial(order)
            y = estimate(q, dq, torque, p, order)
            np.testing.assert_allclose(y[:1777], estimate(q[:1777], dq[:1777], torque[:1777], p, order), atol=1e-10, rtol=1e-10)
            np.testing.assert_allclose(y, estimate(q+10, dq, torque, p, order), atol=1e-8)

    def test_zero_and_sign(self):
        zeros = np.zeros(2000)
        for order in (1, 2):
            p = initial(order)
            p['delta_tau'] = 0.
            np.testing.assert_array_equal(estimate(zeros, zeros, zeros, p, order), zeros)
            np.testing.assert_allclose(estimate(zeros, zeros, zeros+1, p, order), -1., atol=1e-12)

    def test_transfer_equivalence(self):
        f = np.array([1., 10., 100., 300., 800.])
        for order in (1, 2):
            p = initial(order)
            A, B, direct, g = q_matrices(p['J'], p['f_q'], p.get('zeta', 1.), order)
            response = discrete_response(A, B, direct, f)
            den = [1, g] if order == 1 else [1, 2*p['zeta']*g, g*g]
            nums = ([p['J']*g, 0], [g]) if order == 1 else ([p['J']*g*g, 0], [g*g])
            for column, num in enumerate(nums):
                # Independently discretize transfer polynomial, not supplied SS.
                bz, az, _ = cont2discrete((num, den), DT, method='zoh')
                z = np.exp(2j*np.pi*f*DT)
                h = np.polyval(bz.ravel(), z)/np.polyval(az, z)
                np.testing.assert_allclose(response[:, column], h, atol=1e-9, rtol=1e-9)

    def test_dead_zones(self):
        for x in [-10., -.001, 0., .001, 10.]:
            self.assertEqual(dz(x, 0), x)
        qd = 0.
        for q in np.arange(200)*1e-5:
            qd += dz(q-qd, .001)
        self.assertGreater(qd, .0009)
        self.assertLessEqual(abs(q-qd), .001+1e-15)

    def test_lugre_exact_and_memory(self):
        # Constant velocity has closed-form z(t). At rest this state must persist.
        p = initial(2)
        p.update(w0=1., delta_q=0., delta_v=0., delta_vhat=0., delta_tau=0.)
        n = 16000
        velocity = .4
        h = p['tc'] + p['delta_ts']*np.exp(-(velocity/p['vs'])**2)
        lam = p['sigma0']*velocity/h
        z = velocity/lam*(-np.expm1(-lam*np.arange(n)*DT))
        friction = p['sigma0']*z + p['sigma1']*(velocity-lam*z) + p['sigma2']*velocity
        np.testing.assert_allclose(friction[-1], h+p['sigma2']*velocity, atol=1e-12)
        # Feed exact friction: r is zero throughout, isolating the known inertia channel.
        q = np.arange(n)*DT*velocity
        for order in (1, 2):
            po = {k: v for k, v in p.items() if k != 'zeta' or order == 2}
            y = estimate(q, np.full(n, velocity), friction, po, order)
            np.testing.assert_allclose(y, 0., atol=1e-10)
        # Force effectively immediate LPF settling at stop; exact z remains nonzero.
        po = dict(p, f_v=1e9)
        v = np.r_[np.full(n, velocity), np.zeros(1000)]
        q = np.r_[q, np.full(1000, q[-1])]
        torque = np.r_[friction, np.full(1000, p['sigma0']*z[-1])]
        y = estimate(q, v, torque, po, 2)
        A, B, direct, g = q_matrices(po['J'], po['f_q'], po['zeta'], 2)
        x = np.array([0., -po['J']*g*velocity])
        expected = np.empty(len(v))
        for k, vk in enumerate(v):
            expected[k] = x[0]
            x = A@x + B@np.array([vk, 0.])
        np.testing.assert_allclose(y, expected, atol=1e-10)

    def test_validation_and_interpolation(self):
        p = initial(2)
        with self.assertRaises(ValueError):
            estimate([], [], [], p)
        with self.assertRaises(ValueError):
            estimate([0, np.nan], [0, 0], [0, 0], p)
        self.assertIsNone(metrics(np.zeros(10), np.zeros(10))['R2'])
        self.assertIsNone(metrics(np.arange(10.), np.zeros(10))['correlation_coefficient'])

    def test_real_data(self):
        d = load()
        self.assertEqual(len(d['q']), 278982)
        self.assertEqual(len(d['t_lep']), 166479)
        for order in (1, 2):
            p = initial(order)
            estimate(d['q'][:10], d['dq'][:10], d['tau_fb'][:10], p, order)
            start = time.perf_counter()
            y = estimate(d['q'], d['dq'], d['tau_fb'], p, order)
            elapsed = time.perf_counter()-start
            self.assertTrue(np.isfinite(y).all())
            np.testing.assert_allclose(at_lep(d, y), np.interp(d['t_lep'], d['t_motor'], y), atol=1e-12)
            print(f'Q{order} real data: {len(y)} samples, {elapsed:.6f} s', flush=True)

if __name__ == '__main__':
    unittest.main(verbosity=2)
