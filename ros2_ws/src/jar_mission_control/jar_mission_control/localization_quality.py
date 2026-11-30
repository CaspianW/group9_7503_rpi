"""Conservative AMCL confidence gate, independent of simulator ground truth."""
import math


def localization_quality(covariance, age, max_age, max_xy_sigma, max_yaw_sigma):
    if not math.isfinite(age) or not 0 <= age <= max_age:
        return dict(ok=False, reason='stale_amcl')
    if covariance is None or len(covariance) != 36:
        return dict(ok=False, reason='missing_covariance')
    xx, xy, yx, yy, aa = (float(covariance[i]) for i in (0, 1, 6, 7, 35))
    if (not all(math.isfinite(v) for v in (xx, xy, yx, yy, aa)) or
            min(xx, yy, aa) < 0 or abs(xy-yx) > 1e-8 or xx*yy-xy*yx < -1e-12):
        return dict(ok=False, reason='invalid_covariance')
    # Largest principal position variance, including x/y correlation.
    sigma = math.sqrt(max(0., (xx+yy+math.hypot(xx-yy, 2*xy))/2))
    yaw_sigma = math.sqrt(aa)
    ok = sigma <= max_xy_sigma and yaw_sigma <= max_yaw_sigma
    return dict(ok=ok, reason='ready' if ok else 'uncertain_amcl',
                xy_sigma_m=sigma, yaw_sigma_rad=yaw_sigma, age_s=age)
