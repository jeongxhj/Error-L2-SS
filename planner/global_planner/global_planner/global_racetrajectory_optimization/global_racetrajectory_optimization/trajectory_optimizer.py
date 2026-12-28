import numpy as np
import time
import json
import os
from typing import Tuple
import trajectory_planning_helpers as tph
import matplotlib.pyplot as plt
import configparser
from global_racetrajectory_optimization import helper_funcs_glob

"""
Created by:
Luca Schwarzenbach

Documentation:
This is an adaption of the main_globaltraj.py file which allows to call a function to optimize a trajectory and returns
the optimized trajectory, the track boundaries, and the lap time.

Modification notice (LGPL-3.0):
This library is a modified version of https://github.com/TUMFTM/global_racetrajectory_optimization.
- ForzaETH, 2024-03 to 2026-11 (https://github.com/ForzaETH/global_racetrajectory_optimization): installable package with
  this file in place of main_globaltraj.py, check for crossed spline normals disabled, centerline option, car-specific
  veh_params, velocity profile fixed at s=0
- Error-L2-SS, 2026-12-24 and 2026-12-28: minimum time optimization, friction maps, trajectory export, main scripts and
  sample data removed, v_max limited to the speed range of the acceleration tables
"""

# tph (<= 0.79, also master) keeps the 2nd lap after the backward pass of its closed velocity solver. The end of that
# lap never sees the braking needed for the start of the next lap, so the profile jumps at the s=0 seam whenever a
# braking zone starts shortly after it. Running the solver on two laps and keeping the first returned lap gives a lap
# whose end did see the following lap.
_tph_solver_fb_closed = getattr(tph.calc_vel_profile, '__solver_fb_closed')


def _solver_fb_closed_seam_fix(p_ggv, radii, el_lengths, mu=None, **kwargs):
    def double(a):
        return None if a is None else np.concatenate((a, a), axis=0)
    return _tph_solver_fb_closed(p_ggv=double(p_ggv), radii=double(radii), el_lengths=double(el_lengths),
                                 mu=double(mu), **kwargs)[:radii.size]


setattr(tph.calc_vel_profile, '__solver_fb_closed', _solver_fb_closed_seam_fix)

def trajectory_optimizer(input_path: str,
                         track_name: str,
                         curv_opt_type: str,
                         safety_width: float = 0.8,
                         plot: bool = False,
                         veh_params: dict = None) -> Tuple[np.ndarray, np.ndarray, np.ndarray, float]:
    """
    Optimizes a trajectory based on the given input parameters.

    Parameters:
    - input_path (str): The path to the directory with the input files.
    - track_name (str): The name of the track.
    - curv_opt_type (str): The type of curvature optimization to perform. Valid options are "shortest_path", "mincurv",
                                                    "mincurv_iqp", and "centerline" (no optimization, the
                                                    preprocessed reference line gets the same velocity profile).
    - safety_width (float): The safety width for the trajectory. Default is 0.8.
    - plot (bool): Whether to plot the optimized trajectory. Default is False.
    - veh_params (dict): Overrides for veh_params of the vehicle parameter file, e.g. car-specific mass. Default is None.

    Returns:
    - Tuple[np.ndarray, np.ndarray, np.ndarray, float]: A tuple containing the optimized trajectory, the track boundaries, and the lap time.

    Raises:
    - IOError: If the optimization type is unknown.
    - ValueError: If the vehicle parameter file does not exist or is empty.

    """
    # debug and plot options -------------------------------------------------------------------------------------------
    debug = True                                    # print console messages
    plot_opts = {"mincurv_curv_lin": False,         # plot curv. linearization (original and solution based, mincurv only)
                 "raceline": True,                  # plot optimized path
                 "imported_bounds": False,          # plot imported bounds (analyze difference to interpolated bounds)
                 "raceline_curv": True,             # plot curvature profile of optimized path
                 "racetraj_vel": True,              # plot velocity profile
                 "racetraj_vel_3d": True,          # plot 3D velocity profile above raceline
                 "racetraj_vel_3d_stepsize": 0.2,   # [m] vertical lines stepsize in 3D velocity profile plot
                 "spline_normals": False}           # plot spline normals to check for crossings
    
    # vehicle parameter file -------------------------------------------------------------------------------------------
    file_paths = {"veh_params_file": "racecar_f110.ini"}

    # track file (including centerline coordinates + track widths) -----------------------------------------------------
    file_paths["track_name"] = track_name

    # set import options -----------------------------------------------------------------------------------------------
    imp_opts = {"flip_imp_track": False,                # flip imported track to reverse direction
                "set_new_start": False,                 # set new starting point (changes order, not coordinates)
                "new_start": np.array([-2.4, 0.0]),    # [x_m, y_m]
                "min_track_width": None,                # [m] minimum enforced track width (set None to deactivate)
                "num_laps": 1}                          # number of laps to be driven

    # lap time calculation table ---------------------------------------------------------------------------------------
    lap_time_mat_opts = {"use_lap_time_mat": False,             # calculate a lap time matrix (top speeds and scales)
                         "gg_scale_range": [0.3, 1.0],          # range of gg scales to be covered
                         "gg_scale_stepsize": 0.05,             # step size to be applied
                         "top_speed_range": [100.0, 150.0],     # range of top speeds to be simulated [in km/h]
                         "top_speed_stepsize": 5.0,             # step size to be applied
                         "file": "lap_time_matrix.csv"}         # file name of the lap time matrix (stored in "outputs")

    # ------------------------------------------------------------------------------------------------------------------
    # CHECK USER INPUT -------------------------------------------------------------------------------------------------
    # ------------------------------------------------------------------------------------------------------------------

    if curv_opt_type not in ["shortest_path", "mincurv", "mincurv_iqp", "centerline"]:
        raise IOError("Unknown optimization type!")

    # ------------------------------------------------------------------------------------------------------------------
    # INITIALIZATION OF PATHS ------------------------------------------------------------------------------------------
    # ------------------------------------------------------------------------------------------------------------------
    
    # input file path --------------------------------------------------------------------------------------------------
    file_paths["inputs"] = input_path
    
    # get current path
    file_paths["module"] = os.path.dirname(os.path.abspath(__file__))

    # assemble track import path
    file_paths["track_file"] = os.path.join(file_paths["track_name"] + ".csv")

    # assemble export path
    file_paths["lap_time_mat_export"] = os.path.join(file_paths["module"], "outputs", lap_time_mat_opts["file"])

    # ------------------------------------------------------------------------------------------------------------------
    # IMPORT VEHICLE DEPENDENT PARAMETERS ------------------------------------------------------------------------------
    # ------------------------------------------------------------------------------------------------------------------

    # load vehicle parameter file into a "pars" dict
    parser = configparser.ConfigParser()
    pars = {}

    if not parser.read(os.path.join(file_paths["inputs"], file_paths["veh_params_file"])):
        raise ValueError('Specified config file does not exist or is empty!')

    pars["ggv_file"] = json.loads(parser.get('GENERAL_OPTIONS', 'ggv_file'))
    pars["ax_max_machines_file"] = json.loads(parser.get('GENERAL_OPTIONS', 'ax_max_machines_file'))
    pars["stepsize_opts"] = json.loads(parser.get('GENERAL_OPTIONS', 'stepsize_opts'))
    pars["reg_smooth_opts"] = json.loads(parser.get('GENERAL_OPTIONS', 'reg_smooth_opts'))
    pars["veh_params"] = json.loads(parser.get('GENERAL_OPTIONS', 'veh_params'))
    pars["veh_params"].update(veh_params or {})
    pars["vel_calc_opts"] = json.loads(parser.get('GENERAL_OPTIONS', 'vel_calc_opts'))

    if curv_opt_type == 'shortest_path':
        pars["optim_opts"] = json.loads(parser.get('OPTIMIZATION_OPTIONS', 'optim_opts_shortest_path'))

    elif curv_opt_type in ['mincurv', 'mincurv_iqp']:
        pars["optim_opts"] = json.loads(parser.get('OPTIMIZATION_OPTIONS', 'optim_opts_mincurv'))

    # set import path for ggv diagram and ax_max_machines
    file_paths["ggv_file"] = os.path.join(file_paths["inputs"], "veh_dyn_info", pars["ggv_file"])
    file_paths["ax_max_machines_file"] = os.path.join(file_paths["inputs"], "veh_dyn_info",
                                                      pars["ax_max_machines_file"])

    # ------------------------------------------------------------------------------------------------------------------
    # IMPORT TRACK AND VEHICLE DYNAMICS INFORMATION --------------------------------------------------------------------
    # ------------------------------------------------------------------------------------------------------------------

    # save start time
    t_start = time.perf_counter()

    # import track
    reftrack_imp = helper_funcs_glob.src.import_track.import_track(imp_opts=imp_opts,
                                                                   file_path=file_paths["track_file"],
                                                                   width_veh=pars["veh_params"]["width"])

    # import ggv and ax_max_machines
    ggv, ax_max_machines = tph.import_veh_dyn_info.\
        import_veh_dyn_info(ggv_import_path=file_paths["ggv_file"],
                            ax_max_machines_import_path=file_paths["ax_max_machines_file"])

    # the velocity profile solver rejects a v_max beyond the speed range of the acceleration tables
    v_max_tables = min(ggv[-1, 0], ax_max_machines[-1, 0])
    if pars["veh_params"]["v_max"] > v_max_tables:
        print("WARNING: v_max of %.1fm/s is beyond the acceleration tables, limited to %.1fm/s!"
              % (pars["veh_params"]["v_max"], v_max_tables), flush=True)
        pars["veh_params"]["v_max"] = v_max_tables

    # ------------------------------------------------------------------------------------------------------------------
    # PREPARE REFTRACK -------------------------------------------------------------------------------------------------
    # ------------------------------------------------------------------------------------------------------------------
    reftrack_interp, normvec_normalized_interp, a_interp = \
        helper_funcs_glob.src.prep_track.prep_track(reftrack_imp=reftrack_imp,
                                                    reg_smooth_opts=pars["reg_smooth_opts"],
                                                    stepsize_opts=pars["stepsize_opts"],
                                                    debug=debug,
                                                    min_width=imp_opts["min_track_width"])[:3]

    # ------------------------------------------------------------------------------------------------------------------
    # CALL OPTIMIZATION ------------------------------------------------------------------------------------------------
    # ------------------------------------------------------------------------------------------------------------------

    # call optimization
    if curv_opt_type == 'mincurv':
        alpha_opt = tph.opt_min_curv.opt_min_curv(reftrack=reftrack_interp,
                                                  normvectors=normvec_normalized_interp,
                                                  A=a_interp,
                                                  kappa_bound=pars["veh_params"]["curvlim"],
                                                  w_veh=safety_width,
                                                  print_debug=debug,
                                                  plot_debug=False)[0]

    elif curv_opt_type == 'mincurv_iqp':
        alpha_opt, reftrack_interp, normvec_normalized_interp, _, _, _, _ = tph.iqp_handler.\
            iqp_handler(reftrack=reftrack_interp,
                        normvectors=normvec_normalized_interp,
                        A=a_interp,
                        spline_len=np.zeros(reftrack_interp.shape),
                        psi=np.zeros(reftrack_interp.shape),
                        kappa=np.zeros(reftrack_interp.shape),
                        dkappa=np.zeros(reftrack_interp.shape),
                        kappa_bound=pars["veh_params"]["curvlim"],
                        w_veh=safety_width,
                        print_debug=debug,
                        plot_debug=plot_opts["mincurv_curv_lin"],
                        stepsize_interp=pars["stepsize_opts"]["stepsize_reg"],
                        iters_min=pars["optim_opts"]["iqp_iters_min"],
                        curv_error_allowed=pars["optim_opts"]["iqp_curverror_allowed"])

    elif curv_opt_type == 'shortest_path':
        alpha_opt = tph.opt_shortest_path.opt_shortest_path(reftrack=reftrack_interp,
                                                            normvectors=normvec_normalized_interp,
                                                            w_veh=safety_width,
                                                            print_debug=debug)
        half_window = 3
        window = 2*half_window + 1
        print(alpha_opt.shape)
        alpha_opt = np.concatenate((alpha_opt[-half_window:], alpha_opt, alpha_opt[:half_window]), axis = None)
        alpha_opt = np.convolve(alpha_opt, np.ones(window), 'valid')/window
        print(alpha_opt.shape)

    elif curv_opt_type == 'centerline':
        alpha_opt = np.zeros(reftrack_interp.shape[0])

    else:
        raise IOError('Unknown optimization type!')

    # ------------------------------------------------------------------------------------------------------------------
    # INTERPOLATE SPLINES TO SMALL DISTANCES BETWEEN RACELINE POINTS ---------------------------------------------------
    # ------------------------------------------------------------------------------------------------------------------

    raceline_interp, a_opt, coeffs_x_opt, coeffs_y_opt, spline_inds_opt_interp, t_vals_opt_interp, s_points_opt_interp,\
        spline_lengths_opt, el_lengths_opt_interp = tph.create_raceline.\
        create_raceline(refline=reftrack_interp[:, :2],
                        normvectors=normvec_normalized_interp,
                        alpha=alpha_opt,
                        stepsize_interp=pars["stepsize_opts"]["stepsize_interp_after_opt"])

    # ------------------------------------------------------------------------------------------------------------------
    # CALCULATE HEADING AND CURVATURE ----------------------------------------------------------------------------------
    # ------------------------------------------------------------------------------------------------------------------

    # calculate heading and curvature (analytically)
    psi_vel_opt, kappa_opt = tph.calc_head_curv_an.\
        calc_head_curv_an(coeffs_x=coeffs_x_opt,
                          coeffs_y=coeffs_y_opt,
                          ind_spls=spline_inds_opt_interp,
                          t_spls=t_vals_opt_interp)

    # ------------------------------------------------------------------------------------------------------------------
    # CALCULATE VELOCITY AND ACCELERATION PROFILE ----------------------------------------------------------------------
    # ------------------------------------------------------------------------------------------------------------------

    vx_profile_opt = tph.calc_vel_profile.\
        calc_vel_profile(ggv=ggv,
                         ax_max_machines=ax_max_machines,
                         v_max=pars["veh_params"]["v_max"],
                         kappa=kappa_opt,
                         el_lengths=el_lengths_opt_interp,
                         closed=True,
                         filt_window=pars["vel_calc_opts"]["vel_profile_conv_filt_window"],
                         dyn_model_exp=pars["vel_calc_opts"]["dyn_model_exp"],
                         drag_coeff=pars["veh_params"]["dragcoeff"],
                         m_veh=pars["veh_params"]["mass"])

    # calculate longitudinal acceleration profile
    vx_profile_opt_cl = np.append(vx_profile_opt, vx_profile_opt[0])
    ax_profile_opt = tph.calc_ax_profile.calc_ax_profile(vx_profile=vx_profile_opt_cl,
                                                         el_lengths=el_lengths_opt_interp,
                                                         eq_length_output=False)

    # calculate laptime
    t_profile_cl = tph.calc_t_profile.calc_t_profile(vx_profile=vx_profile_opt,
                                                     ax_profile=ax_profile_opt,
                                                     el_lengths=el_lengths_opt_interp)
    print("INFO: Estimated laptime: %.2fs" % t_profile_cl[-1])

    if plot_opts["racetraj_vel"] and plot:
        s_points = np.cumsum(el_lengths_opt_interp[:-1])
        s_points = np.insert(s_points, 0, 0.0)

        plt.plot(s_points, vx_profile_opt)
        plt.plot(s_points, ax_profile_opt)
        plt.plot(s_points, t_profile_cl[:-1])

        plt.grid()
        plt.xlabel("distance in m")
        plt.legend(["vx in m/s", "ax in m/s2", "t in s"])

        plt.show()

    # ------------------------------------------------------------------------------------------------------------------
    # CALCULATE LAP TIMES (AT DIFFERENT SCALES AND TOP SPEEDS) ---------------------------------------------------------
    # ------------------------------------------------------------------------------------------------------------------

    if lap_time_mat_opts["use_lap_time_mat"]:
        os.makedirs(os.path.dirname(file_paths["lap_time_mat_export"]), exist_ok=True)

        # simulate lap times
        ggv_scales = np.linspace(lap_time_mat_opts['gg_scale_range'][0],
                                 lap_time_mat_opts['gg_scale_range'][1],
                                 int((lap_time_mat_opts['gg_scale_range'][1] - lap_time_mat_opts['gg_scale_range'][0])
                                     / lap_time_mat_opts['gg_scale_stepsize']) + 1)
        top_speeds = np.linspace(lap_time_mat_opts['top_speed_range'][0] / 3.6,
                                 lap_time_mat_opts['top_speed_range'][1] / 3.6,
                                 int((lap_time_mat_opts['top_speed_range'][1] - lap_time_mat_opts['top_speed_range'][0])
                                     / lap_time_mat_opts['top_speed_stepsize']) + 1)

        # setup results matrix
        lap_time_matrix = np.zeros((top_speeds.shape[0] + 1, ggv_scales.shape[0] + 1))

        # write parameters in first column and row
        lap_time_matrix[1:, 0] = top_speeds * 3.6
        lap_time_matrix[0, 1:] = ggv_scales

        for i, top_speed in enumerate(top_speeds):
            for j, ggv_scale in enumerate(ggv_scales):
                tph.progressbar.progressbar(i*ggv_scales.shape[0] + j,
                                            top_speeds.shape[0] * ggv_scales.shape[0],
                                            prefix="Simulating laptimes ")

                ggv_mod = np.copy(ggv)
                ggv_mod[:, 1:] *= ggv_scale

                vx_profile_opt = tph.calc_vel_profile.\
                    calc_vel_profile(ggv=ggv_mod,
                                     ax_max_machines=ax_max_machines,
                                     v_max=top_speed,
                                     kappa=kappa_opt,
                                     el_lengths=el_lengths_opt_interp,
                                     dyn_model_exp=pars["vel_calc_opts"]["dyn_model_exp"],
                                     filt_window=pars["vel_calc_opts"]["vel_profile_conv_filt_window"],
                                     closed=True,
                                     drag_coeff=pars["veh_params"]["dragcoeff"],
                                     m_veh=pars["veh_params"]["mass"])

                # calculate longitudinal acceleration profile
                vx_profile_opt_cl = np.append(vx_profile_opt, vx_profile_opt[0])
                ax_profile_opt = tph.calc_ax_profile.calc_ax_profile(vx_profile=vx_profile_opt_cl,
                                                                     el_lengths=el_lengths_opt_interp,
                                                                     eq_length_output=False)

                # calculate lap time
                t_profile_cl = tph.calc_t_profile.calc_t_profile(vx_profile=vx_profile_opt,
                                                                 ax_profile=ax_profile_opt,
                                                                 el_lengths=el_lengths_opt_interp)

                # store entry in lap time matrix
                lap_time_matrix[i + 1, j + 1] = t_profile_cl[-1]
                
        # store lap time matrix to file
        np.savetxt(file_paths["lap_time_mat_export"], lap_time_matrix, delimiter=",", fmt="%.3f")

    # ------------------------------------------------------------------------------------------------------------------
    # DATA POSTPROCESSING ----------------------------------------------------------------------------------------------
    # ------------------------------------------------------------------------------------------------------------------

    # arrange data into one trajectory
    trajectory_opt = np.column_stack((s_points_opt_interp,
                                      raceline_interp,
                                      psi_vel_opt,
                                      kappa_opt,
                                      vx_profile_opt,
                                      ax_profile_opt))
    spline_data_opt = np.column_stack((spline_lengths_opt, coeffs_x_opt, coeffs_y_opt))

    # create a closed race trajectory array
    traj_race_cl = np.vstack((trajectory_opt, trajectory_opt[0, :]))
    traj_race_cl[-1, 0] = np.sum(spline_data_opt[:, 0])  # set correct length

    # print end time
    print("INFO: Runtime from import to final trajectory was %.2fs" % (time.perf_counter() - t_start))

    # ------------------------------------------------------------------------------------------------------------------
    # CHECK TRAJECTORY -------------------------------------------------------------------------------------------------
    # ------------------------------------------------------------------------------------------------------------------

    bound1, bound2 = helper_funcs_glob.src.check_traj.\
        check_traj(reftrack=reftrack_interp,
                   reftrack_normvec_normalized=normvec_normalized_interp,
                   length_veh=pars["veh_params"]["length"],
                   width_veh=pars["veh_params"]["width"],
                   debug=debug,
                   trajectory=trajectory_opt,
                   ggv=ggv,
                   ax_max_machines=ax_max_machines,
                   v_max=pars["veh_params"]["v_max"],
                   curvlim=pars["veh_params"]["curvlim"],
                   mass_veh=pars["veh_params"]["mass"],
                   dragcoeff=pars["veh_params"]["dragcoeff"])

    # ------------------------------------------------------------------------------------------------------------------
    # PLOT RESULTS -----------------------------------------------------------------------------------------------------
    # ------------------------------------------------------------------------------------------------------------------

    if plot:
        # get bound of imported map (for reference in final plot)
        bound1_imp = None
        bound2_imp = None

        if plot_opts["imported_bounds"]:
            # try to extract four times as many points as in the interpolated version (in order to hold more details)
            n_skip = max(int(reftrack_imp.shape[0] / (bound1.shape[0] * 4)), 1)

            _, _, _, normvec_imp = tph.calc_splines.calc_splines(path=np.vstack((reftrack_imp[::n_skip, 0:2],
                                                                                 reftrack_imp[0, 0:2])))

            bound1_imp = reftrack_imp[::n_skip, :2] + normvec_imp * np.expand_dims(reftrack_imp[::n_skip, 2], 1)
            bound2_imp = reftrack_imp[::n_skip, :2] - normvec_imp * np.expand_dims(reftrack_imp[::n_skip, 3], 1)

        # plot results
        helper_funcs_glob.src.result_plots.result_plots(plot_opts=plot_opts,
                                                        width_veh_opt=pars["optim_opts"]["width_opt"],
                                                        width_veh_real=pars["veh_params"]["width"],
                                                        refline=reftrack_interp[:, :2],
                                                        bound1_imp=bound1_imp,
                                                        bound2_imp=bound2_imp,
                                                        bound1_interp=bound1,
                                                        bound2_interp=bound2,
                                                        trajectory=trajectory_opt)

    return traj_race_cl, bound1, bound2, t_profile_cl[-1]  # also return estimated lap time
