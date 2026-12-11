use crate::{hwa, processing};
use alloc::string::ToString;
#[allow(unused_imports)]
use hwa::CoordSel;
#[allow(unused)]
use hwa::HwiContract;
use hwa::PersistentState;
use hwa::make_vector_real;
use hwa::math;
#[allow(unused)]
use hwa::{CommChannel, EventBusSubscriber, EventFlags, EventStatus};
#[allow(unused)]
use math::Real;
use processing::GCodeProcessor;

/// The error marker of the replies, as the hosts recognise it: `Error:` in the Marlin protocol
/// (`marlin-compat`, the only one Marlin hosts and displays parse), `error` otherwise
#[cfg(all(any(test, feature = "integration-test"), feature = "marlin-compat"))]
const ERR: &str = "Error:";
#[cfg(all(any(test, feature = "integration-test"), not(feature = "marlin-compat")))]
const ERR: &str = "error";
/// The reply to an unsupported command: Marlin's `echo:Unknown command: "<code>"` with
/// `marlin-compat`, `error; <code> (NotImplemented)` otherwise
/// (only the host protocol scenarios check it: they are `#[cfg(test)]`)
#[cfg(all(test, feature = "marlin-compat"))]
const NOT_IMPLEMENTED: &str = "Unknown command";
#[cfg(all(test, not(feature = "marlin-compat")))]
const NOT_IMPLEMENTED: &str = "NotImplemented";

// A global static notifier to indicate when task_integration is completed.
// The signaled value is `true` when a scenario failed.
#[cfg(any(test, feature = "integration-test"))]
pub static INTEGRATION_STATUS: PersistentState<hwa::AsyncCsMutexType, bool> =
    PersistentState::new();

/// Name of the first scenario that failed, so that the test harness can fail the test once the
/// executor stops (a scenario reports its failure with [finish_task] instead of panicking).
#[cfg(test)]
pub static INTEGRATION_FAILURE: std::sync::Mutex<Option<&'static str>> = std::sync::Mutex::new(None);

/// The value of a scenario step that must succeed. On failure the integration ends with the
/// failure of the scenario `$test`, reported by [finish_task] as every scenario does, instead of
/// panicking: in an unoptimized build, unwinding a panic through this (huge) task needs more stack
/// than a test thread has (the unwinder of macOS takes ~1.5 MB to parse the unwind information of
/// its poll function), so the process would abort with a stack overflow and the reason be lost.
macro_rules! step_ok {
    ($test:expr, $step:expr, $what:expr) => {
        match $step {
            Ok(value) => value,
            Err(_e) => {
                hwa::error!("{}: {} ({:?})", $test, $what, _e);
                finish_task(Err($test));
                return;
            }
        }
    };
}

/// A scenario step that must fail (see [step_ok])
macro_rules! step_err {
    ($test:expr, $step:expr, $what:expr) => {
        if $step.is_ok() {
            hwa::error!("{}: {}", $test, $what);
            finish_task(Err($test));
            return;
        }
    };
}

#[embassy_executor::task(pool_size = 1)]
pub async fn task_integration(
    mut processor: GCodeProcessor,
    #[cfg(feature = "with-sd-card")] mut card_controller: hwa::types::SDCardController,
    #[cfg(feature = "with-print-job")] mut printer_controller: hwa::controllers::PrinterController,
) {
    #[allow(unused)]
    let expect_immediate = |res| match res {
        processing::CodeExecutionSuccess::OK | processing::CodeExecutionSuccess::CONSUMED => {
            Ok(processing::CodeExecutionSuccess::OK)
        }
        processing::CodeExecutionSuccess::QUEUED => Ok(processing::CodeExecutionSuccess::OK),
        processing::CodeExecutionSuccess::DEFERRED(_) => Err(processing::CodeExecutionFailure::ERR),
    };
    #[allow(unused)]
    let expect_deferred = |res| match res {
        processing::CodeExecutionSuccess::OK | processing::CodeExecutionSuccess::CONSUMED => {
            Err(processing::CodeExecutionFailure::ERR)
        }
        processing::CodeExecutionSuccess::QUEUED => Err(processing::CodeExecutionFailure::ERR),
        processing::CodeExecutionSuccess::DEFERRED(evt) => Ok(evt),
    };

    let event_bus = processor.event_bus.clone();

    let mut subscriber = event_bus.subscriber().await;

    hwa::info!("[task_integration] Waiting for SYS_READY");
    step_ok!(
        "Start-up [SYS_READY]",
        subscriber.ft_wait_until(EventFlags::SYS_READY).await,
        "SYS_READY not reached"
    );

    hwa::info!("[task_integration] Got SYS_READY. Continuing");
    hwa::info!(
        "[task_integration] EventBus status is [{:?}]",
        event_bus.get_status().await
    );
    hwa::info!("##");
    hwa::info!("# Integration_task START.");

    hwa::info!("##");

    // The simulated machine starts every run from its configured initial state: the head 100
    // steps away from every end-stop, the heaters cold
    #[cfg(feature = "native")]
    printhor_hwi_native::simulation::reset();

    {
        let test_name = "T1 [status: M100 (Machine info), M105, M115, M503, M119, M]";

        begin_test(test_name);
        step_ok!(
            test_name,
            processor
                .execute(
                    CommChannel::Internal,
                    &processing::GCodeCmd::new(0, None, processing::GCodeValue::M100),
                    true,
                )
                .await
                .and_then(expect_immediate),
            "M100 failed"
        );

        step_ok!(
            test_name,
            processor
                .execute(
                    CommChannel::Internal,
                    &processing::GCodeCmd::new(0, None, processing::GCodeValue::M105),
                    true,
                )
                .await
                .and_then(expect_immediate),
            "M105 failed"
        );

        step_ok!(
            test_name,
            processor
                .execute(
                    CommChannel::Internal,
                    &processing::GCodeCmd::new(0, None, processing::GCodeValue::M115),
                    true,
                )
                .await
                .and_then(expect_immediate),
            "M115 failed"
        );

        step_ok!(
            test_name,
            processor
                .execute(
                    CommChannel::Internal,
                    &processing::GCodeCmd::new(
                        0,
                        None,
                        processing::GCodeValue::M503(processing::S { s: Some(math::ONE) }),
                    ),
                    true,
                )
                .await
                .and_then(expect_immediate),
            "M503 S1 failed"
        );

        step_ok!(
            test_name,
            processor
                .execute(
                    CommChannel::Internal,
                    &processing::GCodeCmd::new(
                        0,
                        None,
                        processing::GCodeValue::M503(processing::S {
                            s: Some(math::ZERO),
                        }),
                    ),
                    true,
                )
                .await
                .and_then(expect_immediate),
            "M503 S0 failed"
        );

        step_ok!(
            test_name,
            processor
                .execute(
                    CommChannel::Internal,
                    &processing::GCodeCmd::new(0, None, processing::GCodeValue::M114),
                    true,
                )
                .await
                .and_then(expect_immediate),
            "M114 failed"
        );

        step_ok!(
            test_name,
            processor
                .execute(
                    CommChannel::Internal,
                    &processing::GCodeCmd::new(0, None, processing::GCodeValue::M119),
                    true,
                )
                .await
                .and_then(expect_immediate),
            "M119 failed"
        );

        step_ok!(
            test_name,
            processor
                .execute(
                    CommChannel::Internal,
                    &processing::GCodeCmd::new(0, None, processing::GCodeValue::G),
                    true,
                )
                .await
                .and_then(expect_immediate),
            "G (list G commands) failed"
        );

        step_ok!(
            test_name,
            processor
                .execute(
                    CommChannel::Internal,
                    &processing::GCodeCmd::new(
                        0,
                        None,
                        processing::GCodeValue::M117(Some(String::from("hello"))),
                    ),
                    true,
                )
                .await
                .and_then(expect_immediate),
            "M117 failed"
        );

        step_ok!(
            test_name,
            processor
                .execute(
                    CommChannel::Internal,
                    &processing::GCodeCmd::new(
                        0,
                        None,
                        processing::GCodeValue::M118(Some(String::from("hello"))),
                    ),
                    true,
                )
                .await
                .and_then(expect_immediate),
            "M118 failed"
        );

        end_test(test_name);
    }

    // Separator
    hwa::info!("##");

    #[cfg(feature = "with-ps-on")]
    {
        macro_rules! ensure_power {
            ($test_name:expr, $on:expr, $what:expr) => {
                if processor.event_bus.has_flags(EventFlags::ATX_ON).await != $on {
                    hwa::error!("{}: {}", $test_name, $what);
                    finish_task(Err($test_name));
                    return;
                }
            };
        }
        // The power supply at boot: on with with-ps-on-default-on (no M80 sent yet), else off
        let test_name = "T1a [PS-ON at boot]";
        begin_test(test_name);
        ensure_power!(
            test_name,
            cfg!(feature = "with-ps-on-default-on"),
            "the power at boot is not as with-ps-on-default-on says"
        );
        end_test(test_name);

        // M81 and M80 switch it off and on as usual
        let test_name = "T1b [M81 (Power Off)]";
        expect_err("moves and heaters are rejected while the power is off (M81)");
        step_ok!(
            test_name,
            processor
                .execute(
                    CommChannel::Internal,
                    &processing::GCodeCmd::new(0, None, processing::GCodeValue::M81),
                    false,
                )
                .await
                .and_then(expect_immediate),
            "M81 failed"
        );
        ensure_power!(test_name, false, "ATX_ON still set after M81");

        step_err!(
            test_name,
            processor
                .execute(
                    CommChannel::Internal,
                    &processing::GCodeCmd::new(
                        0,
                        None,
                        processing::GCodeValue::G0(processing::FXYZ::from(make_vector_real!(
                            x = 1.0,
                            y = 1.0
                        ))),
                    ),
                    false,
                )
                .await
                .and_then(expect_immediate),
            "G0 allowed while the power is off"
        );

        #[cfg(feature = "with-hot-bed")]
        step_err!(
            test_name,
            processor
                .execute(
                    CommChannel::Internal,
                    &processing::GCodeCmd::new(
                        0,
                        None,
                        processing::GCodeValue::M140(processing::S {
                            s: hwa::make_optional_real!(1.0),
                        }),
                    ),
                    false,
                )
                .await
                .and_then(expect_immediate),
            "M140 allowed while the power is off"
        );

        #[cfg(feature = "with-hot-end")]
        step_err!(
            test_name,
            processor
                .execute(
                    CommChannel::Internal,
                    &processing::GCodeCmd::new(
                        0,
                        None,
                        processing::GCodeValue::M104(processing::HotEndS {
                            s: hwa::make_optional_real!(1.0),
                            ..processing::HotEndS::new()
                        }),
                    ),
                    false,
                )
                .await
                .and_then(expect_immediate),
            "M104 allowed while the power is off"
        );

        #[cfg(feature = "with-fan-layer")]
        step_ok!(
            test_name,
            processor
                .execute(
                    CommChannel::Internal,
                    &processing::GCodeCmd::new(
                        0,
                        None,
                        processing::GCodeValue::M106(processing::SPD::new()),
                    ),
                    false,
                )
                .await
                .and_then(expect_immediate),
            "M106 failed (it does not require power, as in Marlin)"
        );
        #[cfg(feature = "with-fan-layer")]
        step_ok!(
            test_name,
            processor
                .execute(
                    CommChannel::Internal,
                    &processing::GCodeCmd::new(0, None, processing::GCodeValue::M107),
                    false,
                )
                .await
                .and_then(expect_immediate),
            "M107 failed"
        );

        #[cfg(feature = "with-hot-end")]
        step_err!(
            test_name,
            processor
                .execute(
                    CommChannel::Internal,
                    &processing::GCodeCmd::new(
                        0,
                        None,
                        processing::GCodeValue::M109(processing::HotEndSR {
                            s: hwa::make_optional_real!(1.0),
                            ..processing::HotEndSR::new()
                        }),
                    ),
                    false,
                )
                .await
                .and_then(expect_immediate),
            "M109 allowed while the power is off"
        );

        let test_name = "T2 [M80 (Power On)]";

        begin_test(test_name);
        step_ok!(
            test_name,
            processor
                .execute(
                    CommChannel::Internal,
                    &processing::GCodeCmd::new(0, None, processing::GCodeValue::M80),
                    false,
                )
                .await
                .and_then(expect_immediate),
            "M80 failed"
        );
        ensure_power!(test_name, true, "ATX_ON not set after M80");
        end_test(test_name);
    }

    // Separator
    hwa::info!("##");

    #[cfg(feature = "with-trinamic")]
    {
        let test_name = "T3 [M502 (Trinamic set)]";
        begin_test(test_name);
        step_ok!(
            test_name,
            processor
                .execute(
                    CommChannel::Internal,
                    &processing::GCodeCmd::new(0, None, processing::GCodeValue::M502),
                    false,
                )
                .await
                .and_then(expect_immediate),
            "M502 failed"
        );
        end_test(test_name);
    }

    // The health check of the Trinamic drivers (task_trinamic), on the simulated drivers
    #[cfg(all(feature = "native", feature = "with-trinamic", feature = "with-serial-port-1"))]
    {
        let test_name = "T3b [TMC drivers health]";
        begin_test(test_name);
        use printhor_hwi_native::test_hooks;
        macro_rules! ensure {
            ($cond:expr, $what:expr) => {
                if !$cond {
                    hwa::error!("{}: {}", test_name, $what);
                    test_hooks::trinamic_clear_injections();
                    finish_task(Err(test_name));
                    return;
                }
            };
        }
        // Configured after M80 / M502
        ensure!(
            wait_transition(&mut subscriber, EventFlags::TMC_OK, true, 2).await,
            "the drivers are configured"
        );

        // A driver reset (its configuration is lost) is detected, and the drivers configured again.
        // Too fast in the simulator to see TMC_OK cleared: the driver tells it was configured again
        let configured = test_hooks::trinamic_resets_cleared(hwa::CoordSel::X);
        expect_err("a TMC driver reset is detected");
        test_hooks::trinamic_inject_reset(hwa::CoordSel::X);
        let deadline = embassy_time::Instant::now() + embassy_time::Duration::from_secs(5);
        while test_hooks::trinamic_resets_cleared(hwa::CoordSel::X) == configured
            && embassy_time::Instant::now() < deadline
        {
            embassy_time::Timer::after(embassy_time::Duration::from_millis(20)).await;
        }
        ensure!(
            test_hooks::trinamic_resets_cleared(hwa::CoordSel::X) > configured,
            "the reset is detected and the driver configured again"
        );
        ensure!(
            wait_transition(&mut subscriber, EventFlags::TMC_OK, true, 5).await,
            "the drivers are configured again"
        );

        // A driver not answering is lost after some checks in a row: the motion is rejected
        // (bounded wait) until it answers again
        expect_err("a TMC driver does not answer: it is lost and the motion rejected");
        let _ = subscriber.get_status().await;
        test_hooks::trinamic_set_mute(hwa::CoordSel::X, true);
        ensure!(
            wait_transition(&mut subscriber, EventFlags::TMC_OK, false, 15).await,
            "the driver is lost (TMC_OK cleared)"
        );
        #[cfg(feature = "with-x-axis")]
        {
            let mut g1 = processing::GCodeCmd::new(0, None, processing::GCodeValue::G1(processing::EFSXYZ::new()));
            if let processing::GCodeValue::G1(ref mut coords) = g1.value {
                coords.x = Some(math::ONE);
            }
            let result = processor.execute(CommChannel::Internal, &g1, false).await;
            ensure!(
                matches!(result, Err(processing::CodeExecutionFailure::PowerRequired)),
                "a move is rejected while the drivers are not ready"
            );
        }
        test_hooks::trinamic_set_mute(hwa::CoordSel::X, false);
        ensure!(
            wait_transition(&mut subscriber, EventFlags::TMC_OK, true, 10).await,
            "the drivers are configured again once the driver answers"
        );

        // A driver fault halts the machine (SYS_ALARM); configured again after M999 once the
        // fault is gone
        expect_err("a TMC driver fault halts the machine");
        let _ = subscriber.get_status().await;
        test_hooks::trinamic_set_fault(hwa::CoordSel::X, true);
        ensure!(
            wait_transition(&mut subscriber, EventFlags::SYS_ALARM, true, 5).await,
            "the fault raises SYS_ALARM"
        );
        ensure!(
            !event_bus.has_flags(EventFlags::TMC_OK).await,
            "TMC_OK is cleared on a fault"
        );
        test_hooks::trinamic_set_fault(hwa::CoordSel::X, false);
        let _ = processor
            .execute(
                CommChannel::Internal,
                &processing::GCodeCmd::new(0, None, processing::GCodeValue::M999),
                false,
            )
            .await;
        ensure!(
            !event_bus.has_flags(EventFlags::SYS_ALARM).await,
            "M999 clears SYS_ALARM"
        );
        ensure!(
            wait_transition(&mut subscriber, EventFlags::TMC_OK, true, 5).await,
            "the drivers are configured again after M999"
        );
        test_hooks::trinamic_clear_injections();

        // M122: the micro-step counter (MSCNT) of every driver, read over the UART (where each
        // motor stands within its electrical cycle: a step lost shows there), with its `ok`
        #[cfg(feature = "with-motion")]
        {
            let out = serial_exchange("M122\n").await;
            let report = out.lines().find(|l| l.starts_with("echo:M122 MSCNT")).unwrap_or("");
            ensure!(
                out.lines().filter(|l| l.starts_with("ok")).count() == 1
                    && hwa::controllers::TrinamicController::axes()
                        .iter()
                        .all(|axis| report.contains(&alloc::format!(" {}0", axis.name()))),
                alloc::format!("M122 reports the MSCNT of each driver: {:?}", out)
            );
        }
        end_test(test_name);
    }

    #[cfg(feature = "with-motion")]
    {
        let test_name = "T4 [G28 (Homming)]";
        let homing_gcode = processing::GCodeCmd::new(
            0,
            None,
            processing::GCodeValue::G28(processing::EXYZ::new()),
        );

        begin_test(test_name);
        let evt = step_ok!(
            test_name,
            processor
                .execute(CommChannel::Internal, &homing_gcode, false)
                .await
                .and_then(expect_deferred),
            "G28 failed"
        );

        step_ok!(test_name, subscriber.ft_wait_for(evt).await, "G28 did not complete");

        // A legged robot homes every leg to its home pose (the homing point, 0 for every axis):
        // not its first leg (X/Y/Z) parked as the head of a Cartesian printer, which was beyond the
        // reach of the leg (clipped, the leg twisted and lifted)
        #[cfg(feature = "with-motion-anthropomorphic-kinematics")]
        {
            let p = processor.motion_planner.motion_status().get_last_planned_position().world_pos;
            let mut off_home = None;
            p.foreach_values(|coord, v| {
                if v.abs() > hwa::math::Real::from_f32(1.0e-3) && off_home.is_none() {
                    off_home = Some((coord, *v));
                }
            });
            if let Some((coord, v)) = off_home {
                hwa::error!("{}: after G28 {:?} is {:?} instead of the home pose (0)", test_name, coord, v);
                finish_task(Err(test_name));
                return;
            }
        }

        // With the bed leveling it probes the bed (see T45)
        #[cfg(not(feature = "with-mesh-leveling"))]
        hwa::info!("## {} - G29", test_name);
        #[cfg(not(feature = "with-mesh-leveling"))]
        step_ok!(
            test_name,
            processor
                .execute(
                    CommChannel::Internal,
                    &processing::GCodeCmd::new(0, None, processing::GCodeValue::G29),
                    true,
                )
                .await
                .and_then(expect_immediate),
            "G29 failed"
        );
        step_ok!(
            test_name,
            processor
                .execute(
                    CommChannel::Internal,
                    &processing::GCodeCmd::new(0, None, processing::GCodeValue::G29_1),
                    true,
                )
                .await
                .and_then(expect_immediate),
            "G29.1 failed"
        );
        step_ok!(
            test_name,
            processor
                .execute(
                    CommChannel::Internal,
                    &processing::GCodeCmd::new(0, None, processing::GCodeValue::G29_2),
                    true,
                )
                .await
                .and_then(expect_immediate),
            "G29.2 failed"
        );
        end_test(test_name);
    }

    // Separator
    hwa::info!("##");
    #[cfg(feature = "with-motion")]
    {
        let test_name = "T5 [G92 (Reset Position)]";
        let set_pos_gcode = processing::GCodeCmd::new(
            5,
            Some(5),
            processing::GCodeValue::G92(
                hwa::make_vector_real!(e = 0.0, x = 0.0, y = 0.0, z = 0.0).into(),
            ),
        );

        begin_test(test_name);
        step_ok!(
            test_name,
            processor
                .execute(CommChannel::Internal, &set_pos_gcode, false)
                .await
                .and_then(expect_immediate),
            "G92 failed"
        );
        end_test(test_name);
    }

    // Separator
    hwa::info!("##");
    #[cfg(feature = "with-motion")]
    {
        let test_name = "T6 [G4 (Dwell)]";
        let set_pos_gcode = processing::GCodeCmd::new(
            6,
            Some(6),
            processing::GCodeValue::G4(processing::SP::new()),
        );

        begin_test(test_name);
        step_ok!(
            test_name,
            processor
                .execute(CommChannel::Internal, &set_pos_gcode, false)
                .await
                .and_then(expect_deferred),
            "G4 failed"
        );
        end_test(test_name);
    }

    // Separator
    hwa::info!("##");

    #[cfg(feature = "with-sd-card")]
    {
        let test_name = "T7 [M20 (List SDCard)]";
        let gcode = processing::GCodeCmd::new(7, Some(7), processing::GCodeValue::M20(None, false));

        begin_test(test_name);
        step_ok!(
            test_name,
            crate::tasks::task_control::execute(
                &mut processor,
                CommChannel::Internal,
                &gcode,
                #[cfg(feature = "with-sd-card")]
                &mut card_controller,
                #[cfg(feature = "with-print-job")]
                &mut printer_controller,
            )
            .await
            .and_then(expect_immediate),
            "M20 failed"
        );
        end_test(test_name);
    }

    // Separator
    hwa::info!("##");

    #[cfg(feature = "with-sd-card")]
    {
        let test_name = "T8 [M20 (List SDCard)]";
        let gcode = processing::GCodeCmd::new(
            8,
            Some(8),
            processing::GCodeValue::M20(Some("/dir/".to_string()), false),
        );

        begin_test(test_name);
        step_ok!(
            test_name,
            crate::tasks::task_control::execute(
                &mut processor,
                CommChannel::Internal,
                &gcode,
                #[cfg(feature = "with-sd-card")]
                &mut card_controller,
                #[cfg(feature = "with-print-job")]
                &mut printer_controller,
            )
            .await
            .and_then(expect_immediate),
            "M20 /dir/ failed"
        );

        let gcode = processing::GCodeCmd::new(
            8,
            Some(8),
            processing::GCodeValue::M20(Some("/XXX/".to_string()), true),
        );

        expect_err("M20 lists a directory that does not exist");

        step_err!(
            test_name,
            crate::tasks::task_control::execute(
                &mut processor,
                CommChannel::Internal,
                &gcode,
                #[cfg(feature = "with-sd-card")]
                &mut card_controller,
                #[cfg(feature = "with-print-job")]
                &mut printer_controller,
            )
            .await
            .and_then(expect_immediate),
            "M20 of a missing directory did not fail"
        );
        end_test(test_name);
    }
    /*
    #[cfg(feature = "integration-test-move-ortho")]
    {
        let test_name = "T6 []";
        hwa::info!("Testing G1 Ortho");

        let g1_code = tasks::GCodeCmd::new(
            0, None,
            tasks::GCodeValue::G1(tasks::XYZEFS {
                x: Some(Real::new(10, 0)),
                y: None,
                z: None,
                e: None,
                f: None,
                s: None,
            })
        );

        if let Some(_evt) = params
            .processor
            .execute(CommChannel::Internal, &g1_code, false)
            .await
            .and_then(expect_immediate)
            .ok()
        {
            hwa::trace!("-- G1 OK");
        } else {
            hwa::error!("G1 Unexpected state");
            finish_task(Err(()));
            return;
        }
    }

    #[cfg(feature = "integration-test-move-oblique")]
    {
        let test_name = "T7 []";
        hwa::info!("Testing G1 Oblique");

        let g1_code = tasks::GCodeCmd::new(
            0, None,
            tasks::GCodeValue::G1(tasks::XYZEFS {
                x: Some(Real::new(20, 0)),
                y: Some(Real::new(20, 0)),
                z: None,
                e: Some(Real::new(25, 1)),
                f: None,
                s: None,
            })
        );

        if let Some(_evt) = params
            .processor
            .execute(CommChannel::Internal, &g1_code, false)
            .await
            .and_then(expect_immediate)
            .ok()
        {
            hwa::info!("-- G1 Oblique OK");
        } else {
            hwa::error!("G1 Unexpected state");
            finish_task(Err(()));
            return;
        }
    }

    #[cfg(feature = "integration-test-move-boundaries-1")]
    {
        let test_name = "T8 []";
        hwa::info!("Testing G1 boundaries (1)");

        let g1_code = GCodeCmd::new(
            0, None,
            GCodeValue::G1(XYZEFS {
                x: None,
                y: None,
                z: None,
                e: Some(Real::new(-310, 2)),
                f: None,
                s: None,
            })
        );

        if let Some(_evt) = params
            .processor
            .execute(&g1_code, false)
            .await
            .and_then(expect_immediate)
            .ok()
        {
            hwa::info!("-- G1 boundaries (1) OK");
        } else {
            hwa::error!("G1 Unexpected state");
            finish_task(Err(()));
            return;
        }
    }

    #[cfg(feature = "integration-test-move-boundaries")]
    {
        let test_name = "T9 []";
        let g1_code = tasks::GCodeCmd::new(
            0, None,
            tasks::GCodeValue::G1(tasks::XYZEFS {
                x: Some(Real::new(7414, 2)),
                y: Some(Real::new(9066, 2)),
                z: None,
                e: Some(Real::new(335, 4)),
                f: None,
                s: None,
            })
        );

        if let Some(_evt) = params
            .processor
            .execute(CommChannel::Internal, &g1_code, false)
            .await
            .and_then(expect_immediate)
            .ok()
        {
            hwa::info!("-- G1 boundaries (2) OK");
        } else {
            hwa::error!("G1 Unexpected state");
            finish_task(Err(()));
            return;
        }
    }

    #[cfg(feature = "integration-test-dwell")]
    {
        let test_name = "T10 []";
        hwa::info!("Testing G4");
        if let Some(evt) = params
            .processor
            .execute(CommChannel::Internal, &GCodeCmd::new(0, None, GCodeValue::G4), false)
            .await
            .and_then(expect_deferred)
            .ok()
        {
            subscriber.ft_wait_for(evt).await.unwrap();
            hwa::info!("-- G4 OK");
        } else {
            hwa::error!("G4 Unexpected state");
            finish_task(Err(()));
            return;
        }
    }

    #[cfg(feature = "integration-test-set-hotend-temp")]
    {
        let test_name = "T11 []";
        hwa::info!("Testing M104");
        let m104_cmd = GCodeCmd::new(
            0, None,
            GCodeValue::M104(XYZE {
                s: Some(Real::new(235, 0)),
            })
        );
        if !params
            .processor
            .execute(
                CommChannel::Internal,
                &m104_cmd,
                false,
            )
            .await
            .and_then(expect_immediate)
            .is_ok()
        {
            hwa::error!("M104: unexpected result");
        }
        hwa::info!("Testing M109 S235");
        let m109_cmd = GCodeCmd::new(
            0, None,
            GCodeValue::M109(S {
                ln: None,
                s: Some(Real::new(235, 0)),
            })
        );
        if let Some(evt) = params
            .processor
            .execute(
                CommChannel::Internal,
                &m109_cmd,
                false,
            )
            .await
            .and_then(expect_deferred)
            .ok()
        {
            subscriber.ft_wait_for(evt).await.unwrap();
        }
    }
    #[cfg(feature = "integration-test-laser-engrave")]
    {
        let test_name = "T12 []";
        use crate::hwa::controllers::PrinterControllerEvent;

        hwa::info!("Testing GCODE for engraving");
        params
            .printer_controller
            .set(PrinterControllerEvent::SetFile(CommChannel::Internal, String::from("dir/laser.g")))
            .await
            .unwrap();
        match embassy_time::with_timeout(
            embassy_time::Duration::from_secs(5),
            subscriber.ft_wait_for(
                EventStatus::containing(EventFlags::JOB_PAUSED),
            ),
        )
        .await
        {
            Ok(_) => {
                // command resume (eq: M24)
                params
                    .printer_controller
                    .set(PrinterControllerEvent::Resume(CommChannel::Internal))
                    .await
                    .unwrap();
                // wait for job completion
                subscriber
                    .ft_wait_for(EventStatus::containing(EventFlags::JOB_COMPLETED))
                    .await
                    .unwrap();
            }
            Err(_) => {
                hwa::error!("Timeout dispatching engraving job");
                finish_task(Err(()));
                return;
            }
        }
    }
    #[cfg(feature = "integration-test-benchy")]
    {
        let test_name = "T13 []";
        use crate::hwa::controllers::PrinterControllerEvent;

        hwa::info!("Testing GCODE for benchy FDM print");
        params
            .printer_controller
            .set(PrinterControllerEvent::SetFile(CommChannel::Internal, String::from("benchy.g")))
            .await
            .unwrap();
        match embassy_time::with_timeout(
            embassy_time::Duration::from_secs(5),
            subscriber.ft_wait_for(
                printhor_hwa_common::EventStatus::containing(EventFlags::JOB_PAUSED),
            ),
        )
        .await
        {
            Ok(_) => {
                // command resume (eq: M24)
                params
                    .printer_controller
                    .set(PrinterControllerEvent::Resume(CommChannel::Internal))
                    .await
                    .unwrap();
                // wait for job completion
                subscriber
                    .ft_wait_for(printhor_hwa_common::EventStatus::containing(
                        EventFlags::JOB_COMPLETED,
                    ))
                    .await
                    .unwrap();
            }
            Err(_) => {
                hwa::error!("Timeout dispatching benchy job");
                finish_task(Err(()));
                return;
            }
        }
    }
    */

    #[cfg(feature = "with-print-job")]
    {
        let test_name = "T14 [Plotting)]";

        let gcode = processing::GCodeCmd::new(
            8,
            Some(8),
            processing::GCodeValue::M23(Some("dir/laser.g".to_string())),
        );
        begin_test(test_name);
        #[cfg(feature = "with-motion-anthropomorphic-kinematics")]
        expect_err("laser.g is a plot for a Cartesian machine: the targets beyond the reach of the robot leg are clipped");
        let resp = crate::tasks::task_control::execute(
            &mut processor,
            CommChannel::Internal,
            &gcode,
            #[cfg(feature = "with-sd-card")]
            &mut card_controller,
            #[cfg(feature = "with-print-job")]
            &mut printer_controller,
        )
        .await;
        if resp.and_then(expect_immediate).is_err() {
            finish_task(Err(test_name));
            return;
        }

        match embassy_time::with_timeout(
            embassy_time::Duration::from_secs(5),
            subscriber.ft_wait_for(EventStatus::containing(EventFlags::JOB_PAUSED)),
        )
        .await
        {
            Ok(_) => {
                // command resume (eq: M24)

                let gcode = processing::GCodeCmd::new(8, Some(8), processing::GCodeValue::M24);

                let resp = crate::tasks::task_control::execute(
                    &mut processor,
                    CommChannel::Internal,
                    &gcode,
                    #[cfg(feature = "with-sd-card")]
                    &mut card_controller,
                    #[cfg(feature = "with-print-job")]
                    &mut printer_controller,
                )
                .await;
                if resp.and_then(expect_immediate).is_ok() {
                    match embassy_time::with_timeout(
                        embassy_time::Duration::from_secs(1200),
                        subscriber.ft_wait_until(EventFlags::JOB_COMPLETED),
                    )
                    .await
                    {
                        Ok(_r) => {
                            end_test(test_name);
                        }
                        Err(_) => {
                            finish_task(Err(test_name));
                            return;
                        }
                    }
                } else {
                    finish_task(Err(test_name));
                    return;
                }
            }
            Err(_) => {
                //hwa::error!("Timeout expecting pause status");
                finish_task(Err(test_name));
                return;
            }
        }
    }
    // Separator
    hwa::info!("##");

    #[cfg(all(
        feature = "with-print-job",
        not(feature = "anthropomorphic-quad-robot")
    ))]
    {
        let test_name = "T15 [Plotting 2)]";

        let gcode = processing::GCodeCmd::new(
            9,
            Some(9),
            processing::GCodeValue::M23(Some("dir/pen.g".to_string())),
        );
        begin_test(test_name);
        let resp = crate::tasks::task_control::execute(
            &mut processor,
            CommChannel::Internal,
            &gcode,
            #[cfg(feature = "with-sd-card")]
            &mut card_controller,
            #[cfg(feature = "with-print-job")]
            &mut printer_controller,
        )
        .await;
        if resp.and_then(expect_immediate).is_err() {
            finish_task(Err(test_name));
            return;
        }

        match embassy_time::with_timeout(
            embassy_time::Duration::from_secs(5),
            subscriber.ft_wait_for(EventStatus::containing(EventFlags::JOB_PAUSED)),
        )
        .await
        {
            Ok(_) => {
                // command resume (eq: M24)

                let gcode = processing::GCodeCmd::new(10, Some(10), processing::GCodeValue::M24);

                let resp = crate::tasks::task_control::execute(
                    &mut processor,
                    CommChannel::Internal,
                    &gcode,
                    #[cfg(feature = "with-sd-card")]
                    &mut card_controller,
                    #[cfg(feature = "with-print-job")]
                    &mut printer_controller,
                )
                .await;
                if resp.and_then(expect_immediate).is_ok() {
                    match embassy_time::with_timeout(
                        embassy_time::Duration::from_secs(1200),
                        subscriber.ft_wait_until(EventFlags::JOB_COMPLETED),
                    )
                    .await
                    {
                        Ok(_r) => {
                            end_test(test_name);
                        }
                        Err(_) => {
                            finish_task(Err(test_name));
                            return;
                        }
                    }
                } else {
                    finish_task(Err(test_name));
                    return;
                }
            }
            Err(_) => {
                //hwa::error!("Timeout expecting pause status");
                finish_task(Err(test_name));
                return;
            }
        }
    }

    // Separator
    hwa::info!("##");

    #[cfg(all(
        feature = "with-print-job",
        not(feature = "anthropomorphic-quad-robot")
    ))]
    {
        let test_name = "T16 [Benchy)]";

        begin_test(test_name);

        // Set DRY_RUN Mode
        let resp = crate::tasks::task_control::execute(
            &mut processor,
            CommChannel::Internal,
            &(processing::GCodeCmd::new(
                11,
                Some(11),
                processing::GCodeValue::M37(processing::S {
                    s: Some(Real::new(1, 0)),
                }),
            )),
            #[cfg(feature = "with-sd-card")]
            &mut card_controller,
            #[cfg(feature = "with-print-job")]
            &mut printer_controller,
        )
        .await;
        if resp.and_then(expect_immediate).is_ok() {
        } else {
            finish_task(Err(test_name));
            return;
        }

        let gcode = processing::GCodeCmd::new(
            9,
            Some(9),
            processing::GCodeValue::M23(Some("BENCHY.G".to_string())),
        );
        expect_err("BENCHY.G has PrusaSlicer printer checks (M862.x) the parser rejects: the line is skipped");
        let resp = crate::tasks::task_control::execute(
            &mut processor,
            CommChannel::Internal,
            &gcode,
            #[cfg(feature = "with-sd-card")]
            &mut card_controller,
            #[cfg(feature = "with-print-job")]
            &mut printer_controller,
        )
        .await;
        if resp.and_then(expect_immediate).is_ok() {
        } else {
            finish_task(Err(test_name));
            return;
        }

        match embassy_time::with_timeout(
            embassy_time::Duration::from_secs(5),
            subscriber.ft_wait_for(EventStatus::containing(EventFlags::JOB_PAUSED)),
        )
        .await
        {
            Ok(_) => {
                // command resume (eq: M24)

                let gcode = processing::GCodeCmd::new(10, Some(10), processing::GCodeValue::M24);

                let resp = crate::tasks::task_control::execute(
                    &mut processor,
                    CommChannel::Internal,
                    &gcode,
                    #[cfg(feature = "with-sd-card")]
                    &mut card_controller,
                    #[cfg(feature = "with-print-job")]
                    &mut printer_controller,
                )
                .await;
                if resp.and_then(expect_immediate).is_ok() {
                    match embassy_time::with_timeout(
                        embassy_time::Duration::from_secs(1200),
                        subscriber.ft_wait_until(EventFlags::JOB_COMPLETED),
                    )
                    .await
                    {
                        Ok(_r) => {}
                        Err(_) => {
                            finish_task(Err(test_name));
                            return;
                        }
                    }
                } else {
                    finish_task(Err(test_name));
                    return;
                }
            }
            Err(_) => {
                //hwa::error!("Timeout expecting pause status");
                finish_task(Err(test_name));
                return;
            }
        }

        // Unset DRY_RUN Mode
        let resp = crate::tasks::task_control::execute(
            &mut processor,
            CommChannel::Internal,
            &(processing::GCodeCmd::new(
                11,
                Some(11),
                processing::GCodeValue::M37(processing::S {
                    s: Some(Real::new(0, 0)),
                }),
            )),
            #[cfg(feature = "with-sd-card")]
            &mut card_controller,
            #[cfg(feature = "with-print-job")]
            &mut printer_controller,
        )
        .await;
        if resp.and_then(expect_immediate).is_err() {
            finish_task(Err(test_name));
            return;
        }
        end_test(test_name);
    }

    // The host protocol end to end: lines go through serial port 1 (input stream, line parser,
    // task_control and the processor) and the responses are checked as a host would see them.
    #[cfg(all(test, feature = "native", feature = "with-serial-port-1"))]
    {
        let test_name = "T17 [Serial host protocol]";
        begin_test(test_name);
        let checksummed = with_checksum("N1 M115");
        // G92: on a legged robot X/Y/Z are the coordinates of its first leg, and setting X alone
        // (Y and Z kept from the previous scenarios) defines a position beyond the reach of that
        // leg (clipped, with a warning): the whole leg is set to its home pose instead
        let g92 = if cfg!(feature = "with-motion-anthropomorphic-kinematics") { "G92 X0 Y0 Z0\n" } else { "G92 X0\n" };
        // (line, text the response must contain, text it must not contain)
        let cases: [(&str, &[&str], &[&str]); 19] = [
            ("M105\n", &["ok T:"], &[]),
            // The firmware identifies itself (never as Marlin), with its compiled version
            ("M115\n", &["FIRMWARE_NAME", "PrinThor", env!("CARGO_PKG_VERSION")], &["Marlin"]),
            // CRLF end of line: a single response
            ("M114\r\n", &["X:", "Y:", "Z:", "Count:"], &[]),
            // A line number with a valid checksum is accepted
            (checksummed.as_str(), &["FIRMWARE_NAME"], &[]),
            // A wrong checksum is rejected without executing the command
            ("N2 M115*1\n", &["Error:checksum mismatch, Last Line: 1", "Resend: 2"], &["FIRMWARE_NAME"]),
            ("M9999\n", &["M9999", NOT_IMPLEMENTED], &[]),
            ("G1 X1.2.3\n", &[ERR, "ParserError"], &[]),
            ("M20\n", &["Begin file list", "BENCHY.G", "End file list"], &[]),
            ("M23 nonexistent.g\n", &["open failed", ERR], &[]),
            // No job selected: pause and resume are rejected
            ("M25\n", &[ERR], &[]),
            ("M24\n", &[ERR], &[]),
            ("M2\n", &[], &[]),
            ("G4\n", &[], &[]),
            // Text mode (M117 message) with CRLF
            ("M117 Hello world\r\n", &[], &[]),
            ("G90\n", &[], &[]),
            ("G91\n", &[], &[]),
            ("M83\n", &[], &[]),
            (g92, &[], &[]),
            ("M105\n", &["ok T:"], &[]),
        ];
        // Every command gets exactly one `ok` (also after an `error` line), so that hosts that
        // wait for `ok` (OctoPrint, Pronterface) never stall.
        for (line, must, must_not) in cases {
            expect_err_if(line, must);
            let out = serial_exchange(line).await;
            let terminal = out.lines().filter(|l| l.starts_with("ok")).count();
            let content_ok =
                must.iter().all(|m| out.contains(m)) && !must_not.iter().any(|m| out.contains(m));
            if terminal != 1 || !content_ok {
                hwa::error!("{}: {:?} answered {:?}", test_name, line, out.as_str());
                finish_task(Err(test_name));
                return;
            }
        }
        // An empty line gets no response at all
        if !serial_exchange("\n").await.is_empty() {
            hwa::error!("{}: an empty line got a response", test_name);
            finish_task(Err(test_name));
            return;
        }
        end_test(test_name);
    }


    // Writing a file to the SD card (M28 .. M29) through the host serial port: the lines are
    // stored, not executed (also unsupported ones), numbered lines are checked and stripped, and
    // the file is then listed with the size of what was stored
    #[cfg(all(test, feature = "native", feature = "with-serial-port-1", feature = "with-sd-card"))]
    {
        let test_name = "T17b [SD card: M21, M28/M29, M22]";
        begin_test(test_name);
        // T17 accepted N1 (and rejected N2): the next numbered line is N2
        let numbered = with_checksum("N2 G28");
        let bad_checksum = "N3 G1*1\n";
        let cases: [(&str, &[&str], &[&str], usize); 10] = [
            ("M21\n", &["SD card ok"], &[], 1),
            ("M28 NEWFILE.G\n", &["Writing to file: NEWFILE.G"], &[], 1),
            ("G1 X1 ; comment\n", &[], &[ERR, "Unknown"], 1),
            ("M9999 unsupported\n", &[], &[ERR, NOT_IMPLEMENTED], 1),
            (numbered.as_str(), &[], &[ERR], 1),
            // A wrong checksum is rejected (nothing stored): the host resends the line
            (bad_checksum, &["Error:checksum mismatch, Last Line: 2", "Resend: 3"], &[], 1),
            // An empty line: no answer
            ("\n", &[], &[], 0),
            ("M29\n", &["Done saving file."], &[], 1),
            // The lines are executed again
            ("M105\n", &["ok T:"], &[], 1),
            ("M28 TOOLONGNAME.GCODE\n", &["open failed", "InvalidName"], &["Writing"], 1),
        ];
        for (line, must, must_not, oks) in cases {
            expect_err_if(line, must);
            let out = if oks == 0 {
                serial_exchange_timeout(line, embassy_time::Duration::from_millis(300)).await
            } else {
                serial_exchange(line).await
            };
            let terminal = out.lines().filter(|l| l.starts_with("ok")).count();
            let content_ok =
                must.iter().all(|m| out.contains(m)) && !must_not.iter().any(|m| out.contains(m));
            if terminal != oks || !content_ok {
                hwa::error!("{}: {:?} answered {:?}", test_name, line, out.as_str());
                finish_task(Err(test_name));
                return;
            }
        }
        // Listed with the size of what was stored: "G1 X1 ; comment\n" + "M9999 unsupported\n"
        // + "G28\n" (number and checksum stripped)
        let stored = "G1 X1 ; comment\nM9999 unsupported\nG28\n";
        let list = serial_exchange("M20\n").await;
        let expected = alloc::format!("NEWFILE.G {}", stored.len());
        if !list.lines().any(|l| l == expected) {
            hwa::error!("{}: M20 answered {:?} (expected {:?})", test_name, list.as_str(), expected.as_str());
            finish_task(Err(test_name));
            return;
        }
        // Released, then mounted again on demand
        for (line, must) in [
            ("M22\n", "SD card released"),
            ("M20\n", "NEWFILE.G"),
            ("M22\n", "SD card released"),
            ("M21\n", "SD card ok"),
        ] {
            let out = serial_exchange(line).await;
            if !out.contains(must) || out.lines().filter(|l| l.starts_with("ok")).count() != 1 {
                hwa::error!("{}: {:?} answered {:?}", test_name, line, out.as_str());
                finish_task(Err(test_name));
                return;
            }
        }
        // While writing a file, the lines the host has to resend are rejected (not stored): a line
        // number out of sequence (the last one accepted is still N2) and an unreadable line (a
        // checksum that is not a number). M28 needs a file name
        let out_of_sequence = with_checksum("N9 G1 X2");
        let cases: [(&str, &[&str]); 5] = [
            ("M28\n", &["M28: Already writing a file, or no file name"]),
            ("M28 REJECTS.G\n", &["Writing to file: REJECTS.G"]),
            (out_of_sequence.as_str(), &["Error:Line Number is not Last Line Number+1, Last Line: 2", "Resend: 3"]),
            ("G1 X1*abc\n", &["ParserError", "Resend: 3"]),
            ("M29\n", &["Done saving file."]),
        ];
        for (line, must) in cases {
            if line != "M28 REJECTS.G\n" && line != "M29\n" {
                expect_err(line.trim_end());
            }
            let out = serial_exchange(line).await;
            if !must.iter().all(|m| out.contains(m)) || out.lines().filter(|l| l.starts_with("ok")).count() != 1 {
                hwa::error!("{}: {:?} answered {:?}", test_name, line, out.as_str());
                finish_task(Err(test_name));
                return;
            }
        }
        // Nothing was stored
        let list = serial_exchange("M20\n").await;
        if !list.lines().any(|l| l == "REJECTS.G 0") {
            hwa::error!("{}: M20 answered {:?} (expected an empty REJECTS.G)", test_name, list.as_str());
            finish_task(Err(test_name));
            return;
        }
        end_test(test_name);
    }

    // FDM GCode semantics, end to end through the host serial port
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-port-1",
        feature = "with-e-axis",
        feature = "with-hot-end",
        feature = "with-arcs",
        feature = "with-fan-layer",
    ))]
    {
        let test_name = "T18 [FDM GCode semantics]";
        begin_test(test_name);
        use embassy_time::{Duration, Instant};
        let status = processor.motion_planner.motion_status().clone();
        let cfg = processor.motion_planner.motion_config().clone();
        let near = |a: Real, b: f32| (a - Real::from_f32(b)).abs() < Real::from_f32(0.01);
        let mut failures: alloc::vec::Vec<alloc::string::String> = alloc::vec::Vec::new();
        macro_rules! check {
            ($cond:expr, $what:expr) => {
                if !$cond {
                    hwa::error!("{}: check failed: {}", test_name, $what);
                    failures.push(alloc::string::String::from($what));
                }
            };
        }
        // Sends a line, checking it gets `ok` and contains every `must` text
        macro_rules! send {
            ($line:expr, $must:expr) => {{
                let out = serial_exchange_timeout($line, Duration::from_secs(90)).await;
                let ok = out.lines().any(|l| l.starts_with("ok"));
                let content = ($must as &[&str]).iter().all(|m| out.contains(m));
                if !ok || !content {
                    hwa::error!("{}: {:?} answered {:?}", test_name, $line, out.as_str());
                    failures.push(alloc::format!("{:?}", $line));
                }
                out
            }};
        }

        #[cfg(feature = "with-ps-on")]
        send!("M80\n", &[]);
        send!("G90\n", &[]);
        send!("M83\n", &[]);
        check!(status.is_relative_extrusion(), "M83 sets relative extrusion");
        send!("G92 E0\n", &[]);
        check!(near(status.get_logical_e(), 0.0), "G92 E0");

        // F is in units/min and modal
        send!("G1 X10 Y10 F1200\n", &[]);
        check!(
            status.get_feed_rate().map(|f| near(f, 20.0)).unwrap_or(false),
            "F1200 is 20 units/s"
        );
        send!("G1 X11\n", &[]);
        check!(
            status.get_feed_rate().map(|f| near(f, 20.0)).unwrap_or(false),
            "F is modal"
        );

        // Relative and absolute extrusion (cold extrusion allowed for this part)
        send!("M302 P1\n", &[]);
        send!("G1 X12 E2\n", &[]);
        send!("G1 X13 E2\n", &[]);
        check!(near(status.get_logical_e(), 4.0), "M83: E accumulates");
        send!("M82\n", &[]);
        send!("G1 X14 E5\n", &[]);
        check!(near(status.get_logical_e(), 5.0), "M82: E is absolute");
        send!("G91\n", &[]);
        send!("G1 E1\n", &[]);
        check!(near(status.get_logical_e(), 6.0), "G91 makes E relative");
        send!("G90\n", &[]);
        send!("G92 E0\n", &[]);

        // Cold extrusion prevention: the extrusion is skipped, the logical position updated
        send!("M302 P0\n", &[]);
        send!("G1 X15 E3\n", &["cold extrusion prevented"]);
        check!(near(status.get_logical_e(), 3.0), "Cold extrusion keeps the logical E");
        // ...relative (M83: the logical E advances by E), on an arc and a Bézier curve (the
        // motion is done, without the extrusion), and a firmware recover (G11: nothing is done)
        send!("M83\n", &[]);
        send!("G1 X16 E2\n", &["cold extrusion prevented"]);
        check!(near(status.get_logical_e(), 5.0), "M83: a cold extrusion advances the logical E");
        send!("G2 X18 Y10 I1 J0 E1\n", &["cold extrusion prevented"]);
        check!(near(status.get_logical_e(), 6.0), "A cold arc advances the logical E");
        #[cfg(feature = "with-beziers")]
        {
            send!("G5 I1 J1 P-1 Q1 X20 Y10 E1\n", &["cold extrusion prevented"]);
            check!(near(status.get_logical_e(), 7.0), "A cold Bézier curve advances the logical E");
        }
        #[cfg(feature = "with-firmware-retraction")]
        {
            let e_before = status.get_logical_e();
            send!("G11\n", &["cold extrusion prevented"]);
            check!(status.get_logical_e() == e_before, "A cold G11 keeps the logical E");
        }
        send!("M82\n", &[]);
        send!("G92 E0\n", &[]);

        // Temperature limits
        expect_err("M104 S400 is above the maximum temperature");
        let out = serial_exchange("M104 S400\n").await;
        check!(out.contains("too high"), "M104 above the max is rejected");

        // Feed rate and flow percentages
        send!("M220 S150\n", &[]);
        check!(cfg.get_speed_rate() == 150, "M220 S150");
        send!("M220\n", &["FR:150%"]);
        send!("M220 S100\n", &[]);
        send!("M221 S95\n", &[]);
        check!(cfg.get_flow_rate() == 95, "M221 S95");
        send!("M221 S100\n", &[]);

        // Acceleration and steps per unit
        send!("M204 P1250 T1500\n", &[]);
        check!(
            cfg.get_print_accel().map(|a| near(a, 1250.0)).unwrap_or(false)
                && cfg.get_travel_accel().map(|a| near(a, 1500.0)).unwrap_or(false),
            "M204 P/T"
        );
        let original_steps = cfg.get_steps_per_space_unit_as_vector();
        send!("M92 X100\n", &[]);
        check!(
            cfg.get_steps_per_space_unit_as_vector()
                .get_coord(CoordSel::X)
                .map(|v| near(v, 100.0))
                .unwrap_or(false),
            "M92 X100"
        );
        cfg.update_steps_per_space_unit(&original_steps);
        send!("M503\n", &["M92", "M203", "M201", "M204", "M301"]);
        #[cfg(feature = "with-firmware-retraction")]
        send!("M503\n", &["M207 S", "M208 S"]);

        // Arc: half circle from X15 Y10 to X25 Y10, center at X20 Y10
        send!("G2 X25 Y10 I5 J0 F3000\n", &[]);
        let p = status.get_last_planned_position().world_pos;
        check!(
            p.get_coord(CoordSel::X).map(|v| near(v, 25.0)).unwrap_or(false)
                && p.get_coord(CoordSel::Y).map(|v| near(v, 10.0)).unwrap_or(false),
            "G2 ends at the target"
        );
        send!("G3 X15 Y10 R5\n", &[]);
        let p = status.get_last_planned_position().world_pos;
        check!(
            p.get_coord(CoordSel::X).map(|v| near(v, 15.0)).unwrap_or(false),
            "G3 R form ends at the target"
        );
        // Cubic Bézier (G5): from X15 Y10 to X25 Y10, bulging towards +Y
        #[cfg(feature = "with-beziers")]
        {
            send!("G5 I2 J5 P-2 Q5 X25 Y10\n", &[]);
            let p = status.get_last_planned_position().world_pos;
            check!(
                p.get_coord(CoordSel::X)
                    .map(|v| near(v, 25.0))
                    .unwrap_or(false)
                    && p.get_coord(CoordSel::Y)
                        .map(|v| near(v, 10.0))
                        .unwrap_or(false),
                "G5 ends at the target"
            );
            // Without control points, G5 is rejected and the position is kept
            expect_err("G5 without control points is rejected");
            let out = serial_exchange("G5 X15 Y10\n").await;
            check!(out.contains(ERR), "G5 without I/J and P/Q is rejected");
            check!(
                status
                    .get_last_planned_position()
                    .world_pos
                    .get_coord(CoordSel::X)
                    .map(|v| near(v, 25.0))
                    .unwrap_or(false),
                "rejected G5 does not move"
            );
        }

        // M400 waits for the queue
        send!("M400\n", &[]);
        check!(
            event_bus.has_flags(EventFlags::MOV_QUEUE_EMPTY).await,
            "M400 waits until the queue is empty"
        );

        // G4 S is in seconds
        let t0 = Instant::now();
        send!("G4 S1\n", &[]);
        check!(t0.elapsed() >= Duration::from_millis(950), "G4 S1 sleeps 1 second");

        // Layer fan: S in [0, 255]. Queued with the motion: applied once the motion queued before
        // it was executed (M400)
        send!("M106 S127.5\n", &[]);
        send!("M400\n", &[]);
        let fan_power = processor.fan_layer.lock().await.get_power();
        check!((fan_power - 50.0).abs() < 1.5, "M106 S127.5 is 50%");
        send!("M107\n", &[]);
        // Extra fan (M106 P1). The hot-end is cold, so the auto fan does not override it
        #[cfg(feature = "with-fan-extra-1")]
        {
            send!("M106 P1 S127.5\n", &[]);
            send!("M400\n", &[]);
            let fan_power = processor.fan_extra1.lock().await.get_power();
            check!((fan_power - 50.0).abs() < 1.5, "M106 P1 S127.5 is 50% on the extra fan");
            send!("M106 P1 S0\n", &[]);
        }

        // Firmware retraction: G11 recovers what G10 took (its length and its Z lift), whatever
        // M207 says by then (as Marlin); a G10 while retracted does nothing
        #[cfg(feature = "with-firmware-retraction")]
        {
            use hwa::controllers::step_trace;
            let spm = cfg.get_steps_per_space_unit_as_vector();
            let (e_spm, z_spm) = (spm.e.map_or(0.0, |v| v.to_f64()), spm.z.map_or(0.0, |v| v.to_f64()));
            send!("M302 P1\n", &[]);
            send!("M207 S2 F1800 Z0.4\n", &[]);
            check!(near(cfg.get_retraction().length, 2.0), "M207 S2");
            send!("M400\n", &[]);
            let (e0, z0) = (step_trace::extruder().0, step_trace::current()[2]);
            send!("G10\n", &[]);
            send!("G10\n", &[]);
            send!("M400\n", &[]);
            check!(status.is_retracted(), "G10 retracts");
            check!(((e0 - step_trace::extruder().0) as f64 - 2.0 * e_spm).abs() <= 1.0, "G10 retracts 2 mm, once");
            check!(((step_trace::current()[2] - z0) as f64 - 0.4 * z_spm).abs() <= 1.0, "G10 lifts Z 0.4 mm");
            send!("M207 S4 Z0\n", &[]);
            send!("G11\n", &[]);
            send!("M400\n", &[]);
            check!(!status.is_retracted(), "G11 recovers");
            check!((step_trace::extruder().0 - e0).abs() <= 1, "G11 recovers what G10 took, not M207 S4");
            check!((step_trace::current()[2] - z0).abs() <= 1, "G11 lowers the lift of G10");
            // With pressure advance, only the extrusions along the bed are advanced (as Klipper):
            // G10 releases the lead of the extrusion before it, and G11, which moves E along with
            // Z when it lowers the lift, is not advanced. An advanced recover pushes the filament
            // K·ė ahead and pulls it back at its end: an ooze where the print restarts
            #[cfg(feature = "with-pressure-advance")]
            {
                let k0 = cfg.get_pressure_advance().to_f64();
                // The E words in mm of filament (the retraction lengths are)
                #[cfg(feature = "with-volumetric-extrusion")]
                let volumetric = cfg.get_volumetric().enabled;
                #[cfg(feature = "with-volumetric-extrusion")]
                send!("M200 S0\n", &[]);
                send!("M900 K0.5\n", &[]);
                send!("M207 S2 F1800 Z0.4\n", &[]);
                send!("M83\n", &[]);
                send!("M400\n", &[]);
                let (e0, z0) = (step_trace::extruder().0, step_trace::current()[2]);
                // An extrusion, the retract right after it (in the same plan) and a travel
                send!("G1 X40 E1 F1800\n", &[]);
                send!("G10\n", &[]);
                send!("G1 X20\n", &[]);
                send!("M400\n", &[]);
                let (e1, back1) = step_trace::extruder();
                check!(((e1 - e0) as f64 + 1.0 * e_spm).abs() <= 1.0, "With K0.5, G10 releases the lead: 1 mm extruded, 2 mm retracted");
                send!("G11\n", &[]);
                send!("M400\n", &[]);
                let (e2, back2) = step_trace::extruder();
                check!(back2 == back1, "With K0.5, G11 (with a Z lift) is not advanced: no backward steps");
                check!(((e2 - e1) as f64 - 2.0 * e_spm).abs() <= 1.0, "With K0.5, G11 recovers 2 mm");
                check!((step_trace::current()[2] - z0).abs() <= 1, "With K0.5, G11 lowers the lift of G10");
                send!("M82\n", &[]);
                send!("G92 E0\n", &[]);
                send!(alloc::format!("M900 K{}\n", k0).as_str(), &[]);
                #[cfg(feature = "with-volumetric-extrusion")]
                if volumetric {
                    send!("M200 S1\n", &[]);
                }
            }
            send!("M207 S2 F1800 Z0\n", &[]);
            send!("M302 P0\n", &[]);
        }
        send!("M400\n", &[]);

        // Emergency stop and recovery
        expect_err("M112 halts the machine (emergency stop)");
        let out = serial_exchange("M112\n").await;
        check!(out.contains("Printer halted"), "M112 halts");
        check!(event_bus.has_flags(EventFlags::SYS_ALARM).await, "M112 raises SYS_ALARM");
        expect_err("moves are rejected while the machine is halted");
        let out = serial_exchange("G1 X10\n").await;
        check!(out.contains("halted"), "Moves are rejected while halted");
        send!("M999\n", &["G28"]);
        check!(!event_bus.has_flags(EventFlags::SYS_ALARM).await, "M999 clears SYS_ALARM");
        expect_err("moves require homing after M112 (HomingRequired)");
        let out = serial_exchange("G1 X10\n").await;
        check!(out.contains("HomingRequired"), "Homing is required after M112");
        // Virtual homing (the simulator has no real end-stops)
        {
            let pos = hwa::controllers::Position::new_with_world_projection(
                &hwa::Contract::DEFAULT_WORLD_ORIGIN_WU,
            );
            status.update_last_planned_position(0, &pos);
            status.update_current_position(0, &pos);
        }
        send!("M82\n", &[]);
        cfg.apply_defaults();

        if !failures.is_empty() {
            finish_task(Err(test_name));
            return;
        }
        end_test(test_name);
    }

    // Thermal protection: a heater that does not heat must halt the machine
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-port-1",
        feature = "with-hot-end"
    ))]
    {
        let test_name = "T19 [Thermal protection]";
        begin_test(test_name);
        use embassy_time::{Duration, Timer};
        use printhor_hwi_native::test_hooks;
        use printhor_hwi_native::simulation::{self, Heater, ThermalProfile};

        #[cfg(feature = "with-ps-on")]
        let _ = serial_exchange("M80\n").await;
        // A disconnected heater cartridge: the power has no effect
        simulation::configure_heater(
            Heater::HotEnd,
            ThermalProfile { heating_rate_c_per_s: 0.0, ..ThermalProfile::HOT_END },
        );
        // The heating watch period (20 s in the machine configuration) is shortened: the
        // protection logic is the same, only the time it allows to heat changes
        let watch_period_s = {
            let mut h = processor.hot_end.lock().await;
            let configured = h.get_config().watch_period_s;
            h.config_mut().watch_period_s = 3;
            configured
        };
        expect_err("the hot-end does not heat, so the heating watch halts the machine");
        let _ = serial_exchange("M104 S200\n").await;
        test_hooks::serial_port_1_capture_start();
        let halted = embassy_time::with_timeout(
            Duration::from_secs(10),
            subscriber.ft_wait_for(EventStatus::containing(EventFlags::SYS_ALARM)),
        )
        .await;
        Timer::after(Duration::from_millis(500)).await;
        let out = test_hooks::serial_port_1_capture_stop();
        simulation::configure_heater(Heater::HotEnd, ThermalProfile::HOT_END);
        processor.hot_end.lock().await.config_mut().watch_period_s = watch_period_s;
        let target = processor.hot_end.lock().await.get_target_temp();
        let fault = processor.hot_end.lock().await.fault();
        let passed = halted.is_ok()
            && target == 0.0
            && fault == Some(hwa::controllers::HeaterFault::HeatingFailed)
            && out.contains("Error:Heating failed");
        if !passed {
            hwa::error!("{}: halted: {:?} target: {:?} fault: {:?} out: {:?}",
                test_name, halted.is_ok(), Real::from_f32(target), fault, out.as_str());
            finish_task(Err(test_name));
            return;
        }
        // While faulted, the heater can not be turned on
        let out = serial_exchange("M999\n").await;
        let out2 = serial_exchange("M104 S200\n").await;
        let restarted = processor.hot_end.lock().await.get_target_temp() == 200.0;
        let _ = serial_exchange("M104 S0\n").await;
        if !out.contains("ok") || !restarted || out2.contains(ERR) {
            hwa::error!("{}: unable to recover after M999: {:?} {:?}", test_name, out.as_str(), out2.as_str());
            finish_task(Err(test_name));
            return;
        }
        #[cfg(feature = "with-motion")]
        {
            let status = processor.motion_planner.motion_status().clone();
            let pos = hwa::controllers::Position::new_with_world_projection(
                &hwa::Contract::DEFAULT_WORLD_ORIGIN_WU,
            );
            status.update_last_planned_position(0, &pos);
            status.update_current_position(0, &pos);
        }
        end_test(test_name);
    }

    // Heating watch with a thermistor that lags behind the heater: a hot-end shut down by M112 and
    // turned on again after M999 while it cools down goes on cooling for a while at full power. That
    // is not a heating failure: the increase is counted from the lowest temperature
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-port-1",
        feature = "with-hot-end"
    ))]
    {
        let test_name = "T19b [Heating watch after M112 and M999, lagging thermistor]";
        begin_test(test_name);
        use embassy_time::{Duration, Instant, Timer};
        use printhor_hwi_native::simulation::{self, Heater, ThermalProfile};

        #[cfg(feature = "with-ps-on")]
        let _ = serial_exchange("M80\n").await;
        // A slow hot-end whose thermistor lags 8 s behind the cartridge: off for 10 s from 200 ºC,
        // at full power it reads a falling temperature for ~4 s, and 10 s after it is still below
        // the reading when turned on (but more than the watch increase above the lowest)
        simulation::configure_heater(
            Heater::HotEnd,
            ThermalProfile {
                heating_rate_c_per_s: 6.0,
                cooling_coefficient: 0.02,
                sensor_lag_s: 8.0,
                ..ThermalProfile::HOT_END
            },
        );
        simulation::set_heater_temperature(Heater::HotEnd, 200.0);
        // The watch period (20 s in the machine configuration) is shortened to 10 s
        let (watch_period_s, watch_increase) = {
            let mut h = processor.hot_end.lock().await;
            let configured = h.get_config().watch_period_s;
            h.config_mut().watch_period_s = 10;
            (configured, h.get_config().watch_increase)
        };
        let _ = serial_exchange("M104 S200\n").await;
        expect_err("M112 halts the machine (emergency stop)");
        let out = serial_exchange("M112\n").await;
        let halted = out.contains("Printer halted");
        Timer::after(Duration::from_secs(10)).await;
        let _ = serial_exchange("M999\n").await;
        let out = serial_exchange("M104 S220\n").await;
        let start = processor.hot_end.lock().await.get_current_temp();
        // Through the watch deadline (one more control period), sampling as M105 would
        let deadline = Instant::now() + Duration::from_millis(10_000 + 1_500);
        let (mut lowest, mut alarm) = (start, false);
        while Instant::now() < deadline && !alarm {
            Timer::after(Duration::from_millis(500)).await;
            lowest = lowest.min(processor.hot_end.lock().await.get_current_temp());
            alarm = processor.event_bus.has_flags(EventFlags::SYS_ALARM).await;
        }
        let end = processor.hot_end.lock().await.get_current_temp();
        let fault = processor.hot_end.lock().await.fault();
        let heating = processor.hot_end.lock().await.get_target_temp() == 220.0;
        let _ = serial_exchange("M104 S0\n").await;
        simulation::configure_heater(Heater::HotEnd, ThermalProfile::HOT_END);
        processor.hot_end.lock().await.config_mut().watch_period_s = watch_period_s;
        // The scenario is the one of the issue: the temperature dipped, and by the deadline it was
        // still below the increase over the reading when turned on (the old watch faulted)
        let reproduced = lowest < start - 1.0 && end < start + watch_increase;
        let passed = halted && out.contains("ok") && reproduced && !alarm && fault.is_none() && heating;
        if !passed {
            hwa::error!(
                "{}: halted: {} out: {:?} start: {:?} lowest: {:?} end: {:?} alarm: {} fault: {:?} heating: {}",
                test_name, halted, out.as_str(), Real::from_f32(start), Real::from_f32(lowest),
                Real::from_f32(end), alarm, fault, heating
            );
            finish_task(Err(test_name));
            return;
        }
        #[cfg(feature = "with-motion")]
        {
            let status = processor.motion_planner.motion_status().clone();
            let pos = hwa::controllers::Position::new_with_world_projection(
                &hwa::Contract::DEFAULT_WORLD_ORIGIN_WU,
            );
            status.update_last_planned_position(0, &pos);
            status.update_current_position(0, &pos);
        }
        end_test(test_name);
    }

    // Configuration and thermal commands from a host: every command is checked by its response
    // and by its effect on the machine state.
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-port-1",
        feature = "with-hot-end",
        feature = "with-motion"
    ))]
    {
        let test_name = "T20 [Configuration and thermal commands]";
        begin_test(test_name);
        let close = |a: Real, b: f64| (a.to_f64() - b).abs() < 1e-3;
        macro_rules! check {
            ($line:expr, $must:expr) => {
                expect_err_if($line, $must);
                if let Err(e) = serial_expect($line, $must).await {
                    hwa::error!("{}: {}", test_name, e.as_str());
                    finish_task(Err(test_name));
                    return;
                }
            };
        }
        macro_rules! ensure {
            ($cond:expr, $what:expr) => {
                if !$cond {
                    hwa::error!("{}: {}", test_name, $what);
                    finish_task(Err(test_name));
                    return;
                }
            };
        }
        #[cfg(feature = "with-ps-on")]
        check!("M80\n", &["ok"]);
        let cfg = processor.motion_planner.motion_config().clone();
        let initial_speed_rate = cfg.get_speed_rate();
        let initial_flow_rate = cfg.get_flow_rate();
        let default_pid = processor.hot_end.lock().await.get_config().pid;

        // M220/M221: speed and flow overrides, clamped to [10, 999] %
        let fr = alloc::format!("FR:{}%", initial_speed_rate);
        check!("M220\n", &[fr.as_str()]);
        check!("M220 S150\n", &["ok"]);
        ensure!(cfg.get_speed_rate() == 150, "M220 S150 not applied");
        check!("M220 S5\n", &["ok"]);
        ensure!(cfg.get_speed_rate() == 10, "M220 S5 not clamped to 10");
        check!("M220 S999\n", &["ok"]);
        ensure!(cfg.get_speed_rate() == 999, "M220 S999 not applied");
        check!("M220 S1500\n", &["ok"]);
        ensure!(cfg.get_speed_rate() == 999, "M220 S1500 not clamped to 999");
        let flow = alloc::format!("E0 Flow: {}%", initial_flow_rate);
        check!("M221\n", &[flow.as_str()]);
        check!("M221 S95\n", &["ok"]);
        ensure!(cfg.get_flow_rate() == 95, "M221 S95 not applied");
        check!("M221 S300\n", &["ok"]);
        ensure!(cfg.get_flow_rate() == 300, "M221 S300 not applied");
        check!("M221 S1500\n", &["ok"]);
        ensure!(cfg.get_flow_rate() == 999, "M221 S1500 not clamped to 999");
        check!("M221 S5\n", &["ok"]);
        ensure!(cfg.get_flow_rate() == 10, "M221 S5 not clamped to 10");
        check!("M221 S95\n", &["ok"]);
        // Marlin formats: `FR:` without `echo:`, `echo:E0 Flow:`
        let out = serial_exchange("M220\n").await;
        ensure!(out.lines().any(|l| l == "FR:999%"), "M220 report not in Marlin format");
        let out = serial_exchange("M221\n").await;
        ensure!(out.lines().any(|l| l == "echo:E0 Flow: 95%"), "M221 report not in Marlin format");
        // M220 B backs up, R restores (R first, then B saves the percentage there was before)
        check!("M220 S120\n", &["ok"]);
        check!("M220 B S80\n", &["ok"]);
        ensure!(cfg.get_speed_rate() == 80, "M220 B S80 did not set 80");
        check!("M220 R\n", &["ok"]);
        ensure!(cfg.get_speed_rate() == 120, "M220 R did not restore 120");
        check!("M220 S50\n", &["ok"]);
        check!("M220 R B\n", &["ok"]);
        ensure!(cfg.get_speed_rate() == 120, "M220 R B did not restore 120");
        check!("M220 R\n", &["ok"]);
        ensure!(cfg.get_speed_rate() == 50, "M220 R B did not back up the previous 50");
        // M221 T: a single extruder
        check!("M221 T0 S90\n", &["ok"]);
        ensure!(cfg.get_flow_rate() == 90, "M221 T0 S90 not applied");
        check!("M221 T1 S70\n", &["Invalid extruder 1", "ok"]);
        ensure!(cfg.get_flow_rate() == 90, "M221 T1 changed the flow of E0");

        // M204: S sets both accelerations, P and T each one; zero or negative values are ignored.
        // The retract acceleration may come set from an earlier scenario (a sliced job, e.g. the
        // Benchy of T16, sends `M204 P.. R.. T..`): S must just leave it as it is
        let retract_before = cfg.get_retract_accel();
        check!("M204 S1000\n", &["ok"]);
        ensure!(
            cfg.get_print_accel().map(|a| close(a, 1000.0)) == Some(true)
                && cfg.get_travel_accel().map(|a| close(a, 1000.0)) == Some(true),
            "M204 S1000 not applied"
        );
        check!("M204 P500 T800\n", &["ok"]);
        check!("M204 P0 T-5\n", &["ok"]);
        ensure!(
            cfg.get_print_accel().map(|a| close(a, 500.0)) == Some(true)
                && cfg.get_travel_accel().map(|a| close(a, 800.0)) == Some(true),
            "M204 P/T not applied, or zero/negative values not ignored"
        );
        // R: the extruder-only moves (retractions); S does not change it (Marlin)
        ensure!(cfg.get_retract_accel() == retract_before, "M204 S set the retract acceleration");
        check!("M204 R1200\n", &["ok"]);
        check!("M204 R0\n", &["ok"]);
        ensure!(
            cfg.get_retract_accel().map(|a| close(a, 1200.0)) == Some(true)
                && cfg.get_print_accel().map(|a| close(a, 500.0)) == Some(true),
            "M204 R not applied, or zero not ignored"
        );
        check!("M503\n", &["M204 P500.0 R1200.0 T800.0"]);
        check!("M205 X8 Y8\n", &["ok"]);

        // M207/M208: firmware retraction settings (F in units/min)
        #[cfg(feature = "with-e-axis")]
        {
            #[cfg(feature = "with-firmware-retraction")]
            {
                check!("M207 S2.5 F1800 Z0.4\n", &["ok"]);
                check!("M208 S0.1 F1200\n", &["ok"]);
                let r = cfg.get_retraction();
                ensure!(
                    close(r.length, 2.5) && close(r.feed_rate, 30.0) && close(r.z_hop, 0.4)
                        && close(r.recover_extra, 0.1) && close(r.recover_feed_rate, 20.0),
                    "M207/M208 not applied"
                );
                check!("M207 S-3\n", &["ok"]);
                ensure!(close(cfg.get_retraction().length, 3.0), "M207 negative length not made positive");
            }
            // M302: cold extrusion protection
            check!("M302\n", &["Cold extrudes are disabled"]);
            check!("M302 P1\n", &["ok"]);
            check!("M302\n", &["Cold extrudes are enabled"]);
            check!("M302 S170 P0\n", &["ok"]);
            check!("M302\n", &["Cold extrudes are disabled", "170"]);
            check!("M302 P1\n", &["ok"]);
            // G10/G11: firmware retract and recover (accepted without effect without the feature)
            check!("G10\n", &["ok"]);
            check!("G11\n", &["ok"]);
        }

        // M301/M304: PID constants (missing parameters keep their value)
        check!("M301 P20 I1.5 D80\n", &["ok"]);
        ensure!(processor.hot_end.lock().await.get_pid() == (20.0, 1.5, 80.0), "M301 not applied");
        check!("M301 I2\n", &["ok"]);
        ensure!(processor.hot_end.lock().await.get_pid() == (20.0, 2.0, 80.0), "M301 I2 changed other constants");
        #[cfg(feature = "with-hot-bed")]
        {
            check!("M304 P100 I2 D300\n", &["ok"]);
            ensure!(processor.hot_bed.lock().await.get_pid() == (100.0, 2.0, 300.0), "M304 not applied");
        }

        // Hot-end targets: too high is rejected; a reachable one does not wait
        check!("M104 S999\n", &[ERR]);
        ensure!(processor.hot_end.lock().await.get_target_temp() == 0.0, "M104 S999 changed the target");
        check!("M109 S999\n", &[ERR]);
        check!("M109\n", &["ok"]);
        check!("M109 S15\n", &["ok"]);
        ensure!(processor.hot_end.lock().await.get_target_temp() == 15.0, "M109 S15 not applied");
        check!("M109\n", &["ok"]);
        check!("M104 S0\n", &["ok"]);
        ensure!(!processor.hot_end.lock().await.is_on(), "M104 S0 did not turn the hot-end off");

        // Real heating with the simulated thermal model: M109/M190 answer once the heater reached
        // the target, so they take a known, bounded time. The default profiles heat at 10ºC/s
        // (hot-end) and 3ºC/s (bed) at full power from 25ºC
        #[cfg(feature = "native")]
        {
            use embassy_time::{Duration, Instant};
            use printhor_hwi_native::simulation::{self, Heater};
            macro_rules! heat {
                ($line:expr, $heater:expr, $target:expr, $window:expr, $min_s:expr, $max_s:expr) => {
                    let t0 = Instant::now();
                    let out = serial_until($line, "ok", Duration::from_secs($max_s)).await;
                    let elapsed = t0.elapsed();
                    let temp = simulation::heater_temperature($heater);
                    hwa::info!("{}: {:?} took {} ms, at {} ºC", test_name, $line, elapsed.as_millis(), temp);
                    ensure!(out.lines().any(|l| l.starts_with("ok")), alloc::format!("{:?} did not complete: {:?}", $line, out));
                    ensure!(elapsed >= Duration::from_secs($min_s), alloc::format!("{:?} did not wait for the heater", $line));
                    ensure!((temp - $target).abs() <= $window, alloc::format!("{:?} answered at {} ºC", $line, temp));
                    ensure!(simulation::heater_power($heater) > 0.0, alloc::format!("{:?}: the target is not held", $line));
                };
            }
            heat!("M109 S60\n", Heater::HotEnd, 60.0, 3.0, 1, 20);
            check!("M104 S0\n", &["ok"]);
            ensure!(simulation::heater_power(Heater::HotEnd) == 0.0, "M104 S0 did not cut the hot-end power");
            #[cfg(feature = "with-hot-bed")]
            {
                heat!("M190 S40\n", Heater::HotBed, 40.0, 2.0, 2, 20);
                check!("M140 S0\n", &["ok"]);
                ensure!(simulation::heater_power(Heater::HotBed) == 0.0, "M140 S0 did not cut the bed power");
            }
            // Back to the initial state for the checks below
            simulation::reset();
        }

        // Hot-bed targets
        #[cfg(feature = "with-hot-bed")]
        {
            check!("M140 S999\n", &[ERR]);
            check!("M140 S60\n", &["ok"]);
            ensure!(processor.hot_bed.lock().await.get_target_temp() == 60.0, "M140 S60 not applied");
            check!("M140 S0\n", &["ok"]);
            ensure!(!processor.hot_bed.lock().await.is_on(), "M140 S0 did not turn the bed off");
            check!("M190 S999\n", &[ERR]);
            check!("M190\n", &["ok"]);
            check!("M190 S15\n", &["ok"]);
            // M190 R also waits for cooling: at the current temperature it does not wait
            let bed_now = processor.hot_bed.lock().await.get_current_temp();
            let m190r = alloc::format!("M190 R{:.1}\n", bed_now);
            check!(m190r.as_str(), &["ok"]);
            ensure!(processor.hot_bed.lock().await.is_on(), "M190 R did not turn the bed on");
            check!("M140 S0\n", &["ok"]);
        }

        // M303: PID autotune (Marlin's messages)
        check!("M303 E5\n", &[ERR, "PID Autotune failed! Bad heater id"]);
        check!("M303 E0 S999\n", &[ERR, "PID Autotune failed! Temperature too high"]);
        // Answered once it ends (the host can go on polling the temperatures meanwhile)
        let out = serial_until("M303 E0 S150 C3\n", "PID Autotune start", embassy_time::Duration::from_secs(5)).await;
        ensure!(
            out.contains("PID Autotune start") && !out.lines().any(|l| l.starts_with("ok")),
            "M303 did not start, or was answered at once"
        );
        ensure!(processor.hot_end.lock().await.is_autotuning(), "M303 did not start the autotune");
        // Only one at once
        check!("M303 E0 S150 C3\n", &[ERR, "PID Autotune running"]);
        check!("M105\n", &["ok T:"]);
        // A new target interrupts it: the failure is reported and both commands are answered
        let out = serial_oks("M104 S0\n", 2, embassy_time::Duration::from_secs(5)).await;
        ensure!(
            out.contains("PID Autotune failed! Interrupted") && out.lines().filter(|l| l.starts_with("ok")).count() == 2,
            "M104 S0 did not interrupt the autotune and answer M303"
        );
        ensure!(!processor.hot_end.lock().await.is_autotuning(), "M104 S0 did not cancel the autotune");

        // M502: defaults restored
        check!("M502\n", &["Hardcoded Default Settings Loaded", "ok"]);
        ensure!(
            cfg.get_speed_rate() == initial_speed_rate && cfg.get_flow_rate() == initial_flow_rate,
            "M502 did not restore the speed and flow rates"
        );
        ensure!(processor.hot_end.lock().await.get_pid() == default_pid, "M502 did not restore the PID");
        #[cfg(feature = "with-e-axis")]
        check!("M302\n", &["Cold extrudes are disabled"]);

        // Probe deploy/stow, machine info and quick stop
        #[cfg(feature = "with-probe")]
        {
            check!("G31\n", &["ok"]);
            check!("G32\n", &["ok"]);
        }
        check!("M100\n", &["ok"]);
        check!("M410\n", &["ok"]);

        // M112 halts the machine (SYS_ALARM, heaters off) until M999
        check!("M104 S20\n", &["ok"]);
        expect_err("M112 halts the machine (emergency stop)");
        check!("M112\n", &["ok"]);
        ensure!(event_bus.has_flags(EventFlags::SYS_ALARM).await, "M112 did not raise SYS_ALARM");
        ensure!(!processor.hot_end.lock().await.is_on(), "M112 did not turn the heaters off");
        check!("M999\n", &["ok"]);
        ensure!(!event_bus.has_flags(EventFlags::SYS_ALARM).await, "M999 did not clear SYS_ALARM");

        end_test(test_name);
    }

    // SD print jobs from a host, one file per outcome (data/sdcard.img, folder TESTS).
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-port-1",
        feature = "with-print-job",
        feature = "with-motion",
        not(feature = "with-motion-anthropomorphic-kinematics")
    ))]
    {
        let test_name = "T21 [SD print job outcomes]";
        begin_test(test_name);
        use embassy_time::Duration;
        macro_rules! ensure {
            ($cond:expr, $what:expr, $out:expr) => {
                if !$cond {
                    hwa::error!("{}: {}: {:?}", test_name, $what, $out.as_str());
                    finish_task(Err(test_name));
                    return;
                }
            };
        }
        // Selects and starts a job; returns what the host received until `end` (or a timeout)
        macro_rules! job {
            ($file:expr, $end:expr) => {{
                let sel = serial_until(alloc::format!("M23 {}\n", $file).as_str(), "ok", Duration::from_secs(20)).await;
                ensure!(sel.lines().any(|l| l.starts_with("ok")) && !sel.contains(ERR), "M23 failed", sel);
                serial_until("M24\n", $end, Duration::from_secs(60)).await
            }};
        }

        // Power on first: otherwise NOHOME.G would abort because of the power (PowerRequired)
        // instead of the missing homing, and the test would pass for the wrong reason.
        #[cfg(feature = "with-ps-on")]
        {
            let out = serial_until("M80\n", "ok", Duration::from_secs(20)).await;
            ensure!(out.contains("ok"), "M80 failed", out);
        }
        // A move without homing aborts the job. The position is invalidated here: T20 (which
        // ends with M112) does not run in every configuration (e.g. without a hot-end)
        processor.motion_planner.motion_status().invalidate_position();
        expect_err("NOHOME.G moves without homing: the job is aborted (HomingRequired)");
        let out = job!("TESTS/NOHOME.G", "Job aborted");
        ensure!(out.contains("Job aborted"), "NOHOME.G was not aborted", out);
        ensure!(!event_bus.has_flags(EventFlags::JOB_PRINTING).await, "still printing after abort", out);
        let out = serial_until("G28\n", "ok", Duration::from_secs(30)).await;
        ensure!(out.lines().any(|l| l.starts_with("ok")), "G28 failed", out);

        // Unsupported and malformed lines are skipped: the job completes
        expect_err("NOTIMPL.G has an unsupported (M9999) and a malformed line: both are skipped");
        let out = job!("TESTS/NOTIMPL.G", "Done printing file");
        ensure!(out.contains("Done printing file"), "NOTIMPL.G did not complete", out);
        ensure!(out.contains("Ignoring gcode not supported"), "M9999 not reported", out);
        ensure!(event_bus.has_flags(EventFlags::JOB_COMPLETED).await, "JOB_COMPLETED not set", out);

        // A command rejected by the firmware aborts the job
        #[cfg(feature = "with-hot-end")]
        {
            expect_err("ERRTEMP.G sets a temperature above the maximum: the job is aborted");
            let out = job!("TESTS/ERRTEMP.G", "Job aborted");
            ensure!(out.contains("Job aborted"), "ERRTEMP.G was not aborted", out);
            ensure!(out.contains("too high"), "ERRTEMP.G abort reason not reported to the host", out);
            ensure!(processor.hot_end.lock().await.get_target_temp() == 0.0, "M104 S999 changed the target", out);
        }

        // M2 inside the file terminates the job
        let out = job!("TESTS/M2.G", "Print job terminated");
        ensure!(out.contains("Print job terminated"), "M2.G was not terminated", out);

        // A move after the power is switched off (M81) aborts the job
        #[cfg(feature = "with-ps-on")]
        {
            expect_err("NOPOWER.G moves after M81: the job is aborted (PowerRequired)");
            let out = job!("TESTS/NOPOWER.G", "Job aborted");
            ensure!(out.contains("Job aborted"), "NOPOWER.G was not aborted", out);
            let out = serial_until("M80\n", "ok", Duration::from_secs(20)).await;
            ensure!(out.contains("ok"), "M80 failed", out);
            // After a power cycle the machine can be homed again
            let out = serial_until("G28\n", "ok", Duration::from_secs(30)).await;
            ensure!(out.lines().any(|l| l.starts_with("ok")), "G28 after M80 failed", out);
        }

        // Pause and resume a long job, then abort it from the host (M2)
        let sel = serial_until("M23 TESTS/LONG.G\n", "ok", Duration::from_secs(20)).await;
        ensure!(sel.contains("ok"), "M23 TESTS/LONG.G failed", sel);
        let out = serial_until("M24\n", "Print job resumed", Duration::from_secs(20)).await;
        ensure!(out.contains("Print job resumed"), "M24 failed", out);
        let out = serial_until("M25\n", "Print job paused", Duration::from_secs(20)).await;
        ensure!(out.contains("Print job paused"), "M25 failed", out);
        let paused = embassy_time::with_timeout(
            Duration::from_secs(30),
            subscriber.ft_wait_for(EventStatus::containing(EventFlags::JOB_PAUSED)),
        )
        .await;
        ensure!(paused.is_ok(), "JOB_PAUSED not set after M25", out);
        let out = serial_until("M24\n", "Print job resumed", Duration::from_secs(20)).await;
        ensure!(out.contains("Print job resumed"), "M24 did not resume", out);
        let out = serial_until("M2\n", "Job aborted", Duration::from_secs(30)).await;
        ensure!(out.contains("Job aborted"), "M2 did not abort the job", out);

        // An emergency stop during the job halts the machine. The job task waits while halted, and
        // after M999 the job is aborted (it must not resume nor complete).
        // The job is closed when the alarm makes its next command fail (the abort may be reported
        // anywhere from M112 to M999): checked by the state, it must not resume nor complete
        expect_err("ALARM.G has an M112: the machine halts and the job is aborted");
        let out = job!("TESTS/ALARM.G", "Printer halted");
        ensure!(out.contains("Emergency stop (M112)"), "M112 in ALARM.G did not halt", out);
        ensure!(event_bus.has_flags(EventFlags::SYS_ALARM).await, "SYS_ALARM not set by M112", out);
        let out = serial_until("M999\n", "ok", Duration::from_secs(30)).await;
        embassy_time::Timer::after(Duration::from_millis(500)).await;
        ensure!(
            !out.contains("Done printing file")
                && !event_bus.has_flags(EventFlags::JOB_COMPLETED).await
                && !event_bus.has_flags(EventFlags::JOB_PAUSED).await
                && !printer_controller.is_busy().await,
            "ALARM.G was not aborted after M999",
            out
        );
        ensure!(!event_bus.has_flags(EventFlags::SYS_ALARM).await, "M999 did not clear SYS_ALARM", out);
        ensure!(!event_bus.has_flags(EventFlags::JOB_PRINTING).await, "still printing after the abort", out);

        // Regression: a finished or aborted job must release its file. The same file can be
        // printed twice, and every file (including those of T14-T16) can be opened again.
        let out = serial_until("G28\n", "ok", Duration::from_secs(30)).await;
        ensure!(out.lines().any(|l| l.starts_with("ok")), "G28 failed", out);
        for _ in 0..2 {
            expect_err("NOTIMPL.G has an unsupported (M9999) and a malformed line: both are skipped");
            let out = job!("TESTS/NOTIMPL.G", "Done printing file");
            ensure!(out.contains("Done printing file"), "NOTIMPL.G could not be printed again", out);
        }
        for f in [
            "TESTS/NOHOME.G", "TESTS/NOTIMPL.G", "TESTS/ERRTEMP.G", "TESTS/M2.G", "TESTS/NOPOWER.G",
            "TESTS/ALARM.G", "TESTS/LONG.G", "dir/pen.g", "dir/laser.g", "benchy.g",
        ] {
            let opened = card_controller.new_stream(f).await;
            let ok = opened.is_ok();
            if let Ok(stream) = opened {
                stream.close().await;
            }
            ensure!(ok, "a file was left open by a previous job", alloc::string::String::from(f));
        }
        let opened = card_controller.opened_entries_count().await;
        ensure!(opened == 0, "card entries leaked after the jobs", alloc::format!("{} entries", opened));

        // Hot swap: the card is taken out during a job, then put back. The job is aborted (not
        // completed), the commands fail without halting nor blocking the firmware, and once the
        // card is back it is mounted again by itself (no M21 needed)
        {
            use printhor_hwi_native::test_hooks::sd_card_set_inserted;
            let sel = serial_until("M23 TESTS/LONG.G\n", "ok", Duration::from_secs(20)).await;
            ensure!(sel.contains("ok"), "M23 TESTS/LONG.G failed", sel);
            let out = serial_until("M24\n", "Print job resumed", Duration::from_secs(20)).await;
            ensure!(out.contains("Print job resumed"), "M24 failed", out);
            expect_err("The card is taken out during LONG.G: the read fails and the job is aborted");
            sd_card_set_inserted(false);
            let out = serial_until("M27\n", "Job aborted", Duration::from_secs(60)).await;
            ensure!(
                out.contains("SD card read failed") && out.contains("Job aborted") && !out.contains("Done printing file"),
                "the job was not aborted when the card was taken out",
                out
            );
            let flags = event_bus.get_status().await;
            ensure!(
                !flags.intersects(EventFlags::JOB_PRINTING | EventFlags::JOB_COMPLETED | EventFlags::SYS_ALARM),
                "wrong flags after the card was taken out",
                alloc::format!("{:?}", flags)
            );
            let opened = card_controller.opened_entries_count().await;
            ensure!(opened == 0, "the aborted job left entries open", alloc::format!("{} entries", opened));

            // Without the card: errors, and the machine goes on answering
            expect_err("No card: M20, M23 and M21 fail");
            let out = serial_until("M20\n", "Unable to list", Duration::from_secs(20)).await;
            ensure!(out.contains("Unable to list") && out.contains("ok"), "M20 without card", out);
            let out = serial_until("M23 TESTS/NOTIMPL.G\n", "ok", Duration::from_secs(20)).await;
            ensure!(out.contains("open failed"), "M23 without card", out);
            let out = serial_until("M21\n", "ok", Duration::from_secs(20)).await;
            ensure!(out.contains("SD init fail"), "M21 without card", out);
            let out = serial_until("M105\n", "ok", Duration::from_secs(20)).await;
            ensure!(out.contains("ok"), "the firmware stopped answering without card", out);

            // The card is back: listed and printed again without M21
            sd_card_set_inserted(true);
            let list = serial_until("M20\n", "End file list", Duration::from_secs(20)).await;
            ensure!(list.contains("BENCHY.G") && list.contains("End file list"), "M20 after the card came back", list);
            expect_err("NOTIMPL.G has an unsupported (M9999) and a malformed line: both are skipped");
            let out = job!("TESTS/NOTIMPL.G", "Done printing file");
            ensure!(out.contains("Done printing file"), "NOTIMPL.G after the card came back", out);

            // Taken out and back between commands, with the volume open: M20 (retried after the
            // failure) and M21 (initializes the card again) work
            sd_card_set_inserted(false);
            let _ = serial_until("M20\n", "ok", Duration::from_secs(20)).await;
            sd_card_set_inserted(true);
            let out = serial_until("M21\n", "ok", Duration::from_secs(20)).await;
            ensure!(out.contains("SD card ok"), "M21 after the card came back", out);
            let list = serial_until("M20\n", "End file list", Duration::from_secs(20)).await;
            ensure!(list.contains("BENCHY.G"), "M20 after M21", list);
            let opened = card_controller.opened_entries_count().await;
            ensure!(opened == 0, "card entries leaked after the hot swap", alloc::format!("{} entries", opened));
        }

        end_test(test_name);
    }

    // The job events queued while the print job task does not consume them (held at its gate; on
    // the machine: while it opens a file, or waits for an alarm to clear). Each one is taken for
    // the file selection it belongs to, not for the status the later ones left:
    // 1. The file of M23 gone (the card taken out) before the task opened it, and M24 accepted
    //    meanwhile: the error is reported, the M24 finds no file and starts nothing, and the machine
    //    is back to Ready (a M24 is rejected).
    // 2. M24, M524, M23 of another file and M24: the aborted file (still open) is not resumed, the
    //    new one is printed, and no entry is left open on the card.
    // 3. M23, M524 and M23 of another file, the first one gone when it is opened: its error does
    //    not clear the second selection, which M24 then prints.
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-port-1",
        feature = "with-print-job",
        feature = "with-motion",
        not(feature = "with-motion-anthropomorphic-kinematics")
    ))]
    {
        let test_name = "T21b [Job events queued: each for its own file selection]";
        begin_test(test_name);
        use crate::tasks::task_print_job::event_gate;
        use embassy_time::{Duration, Instant, Timer};
        use printhor_hwi_native::test_hooks::{self, sd_card_set_inserted};
        macro_rules! ensure {
            ($cond:expr, $what:expr, $out:expr) => {
                if !$cond {
                    hwa::error!("{}: {}: {:?}", test_name, $what, $out);
                    event_gate::allow(-1);
                    sd_card_set_inserted(true);
                    let _ = serial_until("M27 S0\n", "ok", Duration::from_secs(5)).await;
                    finish_task(Err(test_name));
                    return;
                }
            };
        }
        // Closes the gate, until the task waits there (after its idle period: a second with M27 S1,
        // the first time up to the ten seconds it was already waiting for)
        macro_rules! hold {
            () => {{
                event_gate::allow(0);
                let t0 = Instant::now();
                while !event_gate::held() && t0.elapsed() < Duration::from_secs(15) {
                    Timer::after(Duration::from_millis(5)).await;
                }
                ensure!(event_gate::held(), "the print job task did not reach the gate", "");
            }};
        }
        // A job command, answered at once (it only queues its event)
        macro_rules! sent {
            ($line:expr, $must:expr) => {{
                let out = serial_until($line, "ok", Duration::from_secs(10)).await;
                ensure!(
                    out.lines().any(|l| l.starts_with("ok")) && out.contains($must) && !out.contains(ERR),
                    alloc::format!("{:?} not accepted", $line),
                    out
                );
            }};
        }
        // What port 1 receives once the gate lets `events` through (negative: all of them), until
        // `needle` (or a timeout)
        macro_rules! released {
            ($events:expr, $needle:expr) => {{
                test_hooks::serial_port_1_capture_start();
                event_gate::allow($events);
                let t0 = Instant::now();
                while !test_hooks::serial_port_1_captured().contains($needle) && t0.elapsed() < Duration::from_secs(10) {
                    Timer::after(Duration::from_millis(5)).await;
                }
                Timer::after(RESPONSE_GRACE).await;
                test_hooks::serial_port_1_capture_stop()
            }};
        }
        #[cfg(feature = "with-ps-on")]
        let _ = serial_until("M80\n", "ok", Duration::from_secs(5)).await;
        // The idle period of the task: a second (it reaches the gate within it)
        let _ = serial_until("M27 S1\n", "ok", Duration::from_secs(5)).await;

        // 1. The file gone before its opening, M24 accepted meanwhile
        hold!();
        sent!("M23 TESTS/M2.G\n", "Now fresh file");
        sd_card_set_inserted(false);
        sent!("M24\n", "Print job resumed");
        expect_err("the file of M23 is gone (the card out) when the print job task opens it");
        let out = released!(-1, "error; SetFile");
        ensure!(
            out.contains("error; SetFile") && !out.contains("File opened") && !out.contains("Print job terminated"),
            "the file gone before its opening was not reported, or a job started",
            out
        );
        Timer::after(Duration::from_millis(100)).await;
        let flags = event_bus.get_status().await;
        ensure!(
            !flags.intersects(EventFlags::JOB_PRINTING | EventFlags::JOB_PAUSED),
            "a job is still selected or running",
            alloc::format!("{:?}", flags)
        );
        sd_card_set_inserted(true);
        expect_err("M24 with no file selected");
        let out = serial_until("M24\n", "ok", Duration::from_secs(10)).await;
        ensure!(out.contains("NoFileSelected"), "the machine is not back to Ready", out);

        // 2. A M24 of the file aborted after it (M524), then another file selected and started. Had
        // the aborted one (LONG.G) been resumed, it would fail at its first move (no homing:
        // `Job aborted (error at line`) or run for long (M2.G not printed meanwhile)
        let out = serial_until("M23 TESTS/LONG.G\n", "File selected", Duration::from_secs(10)).await;
        ensure!(out.contains("File opened: TESTS/LONG.G"), "M23 TESTS/LONG.G", out);
        hold!();
        sent!("M24\n", "Print job resumed");
        sent!("M524\n", "Print job aborted");
        sent!("M23 TESTS/M2.G\n", "Now fresh file");
        sent!("M24\n", "Print job resumed");
        let out = released!(-1, "Print job terminated");
        ensure!(
            out.contains("Job aborted")
                && out.contains("File opened: TESTS/M2.G")
                && out.contains("Print job terminated")
                && !out.contains("Job aborted (error"),
            "the aborted file was resumed, or the new one not printed",
            out
        );
        let opened = card_controller.opened_entries_count().await;
        ensure!(opened == 0, "entries left open on the card", alloc::format!("{} entries", opened));

        // 3. The first file of two selections gone when it is opened: the second one is kept
        hold!();
        sent!("M23 TESTS/LONG.G\n", "Now fresh file");
        sent!("M524\n", "Print job aborted");
        sent!("M23 TESTS/M2.G\n", "Now fresh file");
        sd_card_set_inserted(false);
        expect_err("the first file selected is gone (the card out) when the print job task opens it");
        let out = released!(1, "error; SetFile");
        ensure!(out.contains("error; SetFile"), "the first file gone was not reported", out);
        let t0 = Instant::now();
        while !event_gate::held() && t0.elapsed() < Duration::from_secs(5) {
            Timer::after(Duration::from_millis(5)).await;
        }
        sd_card_set_inserted(true);
        let out = released!(-1, "File selected");
        ensure!(out.contains("File opened: TESTS/M2.G"), "the second file was not opened", out);
        let out = serial_until("M24\n", "Print job terminated", Duration::from_secs(10)).await;
        ensure!(
            out.contains("Print job resumed") && out.contains("Print job terminated"),
            "the second selection was lost to the error of the first one",
            out
        );

        let _ = serial_until("M27 S0\n", "ok", Duration::from_secs(5)).await;
        end_test(test_name);
    }

    // Arcs (G2/G3) and extrusion modes from a host: the planned end position and the logical E
    // are checked after every command, and invalid arcs must be rejected without moving. Only with
    // the arcs (`with-arcs`): without them G2/G3 are not implemented
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-arcs",
        feature = "with-serial-port-1",
        feature = "with-motion",
        feature = "with-x-axis",
        feature = "with-y-axis",
        not(feature = "with-motion-anthropomorphic-kinematics")
    ))]
    {
        let test_name = "T22 [Arcs and extrusion modes]";
        begin_test(test_name);
        use embassy_time::Duration;
        // Motion commands answer when the move is queued: when the queue is full that waits for
        // room (flow control), so the response may take longer than a second.
        macro_rules! check {
            ($line:expr, $must:expr) => {
                expect_err_if($line, $must);
                let out = serial_until($line, "ok", Duration::from_secs(15)).await;
                let oks = out.lines().filter(|l| l.starts_with("ok")).count();
                let must: &[&str] = $must;
                if oks != 1 || !must.iter().all(|m| out.contains(m)) {
                    hwa::error!("{}: {:?} answered {:?}", test_name, $line, out.as_str());
                    finish_task(Err(test_name));
                    return;
                }
            };
        }
        let status = processor.motion_planner.motion_status().clone();
        macro_rules! at {
            ($x:expr, $y:expr, $what:expr) => {
                let p = status.get_last_planned_position().world_pos;
                let (x, y) = (
                    p.get_coord(hwa::CoordSel::X).map(|v| v.to_f64()).unwrap_or(f64::NAN),
                    p.get_coord(hwa::CoordSel::Y).map(|v| v.to_f64()).unwrap_or(f64::NAN),
                );
                if (x - $x).abs() > 1e-3 || (y - $y).abs() > 1e-3 {
                    hwa::error!("{}: {}: at ({}, {}) instead of ({}, {})", test_name, $what, x, y, $x, $y);
                    finish_task(Err(test_name));
                    return;
                }
            };
        }
        #[cfg(feature = "with-ps-on")]
        check!("M80\n", &["ok"]);
        let out = serial_until("G28\n", "ok", Duration::from_secs(30)).await;
        if !out.lines().any(|l| l.starts_with("ok")) {
            hwa::error!("{}: G28 failed: {:?}", test_name, out.as_str());
            finish_task(Err(test_name));
            return;
        }
        check!("G17\n", &["ok"]);
        check!("G94\n", &["ok"]);
        check!("G90\n", &["ok"]);
        check!("G1 X50 Y50 F3000\n", &["ok"]);
        at!(50.0, 50.0, "G1");
        // R form: positive R is the short arc, negative R the long one
        check!("G2 X60 Y50 R5\n", &["ok"]);
        at!(60.0, 50.0, "G2 R");
        check!("G3 X50 Y50 R-5\n", &["ok"]);
        at!(50.0, 50.0, "G3 R-");
        // I/J form, and a full circle (same start and end point)
        check!("G3 X60 Y50 I5 J0\n", &["ok"]);
        at!(60.0, 50.0, "G3 IJ");
        check!("G2 X60 Y50 I-5 J0\n", &["ok"]);
        at!(60.0, 50.0, "G2 full circle");
        // Relative coordinates
        check!("G91\n", &["ok"]);
        check!("G2 X10 Y0 R5\n", &["ok"]);
        at!(70.0, 50.0, "relative G2");
        check!("G90\n", &["ok"]);
        // Invalid arcs are rejected and do not move
        check!("G2 X80 Y80\n", &[ERR]);
        check!("G2 X70 Y50 R5\n", &[ERR]);
        check!("G2 X80 Y50 I0 J0\n", &[ERR]);
        at!(70.0, 50.0, "after the invalid arcs");
        // The plane of the arcs (G18 ZX, G19 YZ): the center offsets are those of the plane axes
        // (K/I, J/K) and the axis normal to the plane does not move. The geometry (the sense of
        // each plane) is checked by the unit tests of `motion_control::arc`
        #[cfg(feature = "with-z-axis")]
        {
            macro_rules! at3 {
                ($x:expr, $y:expr, $z:expr, $what:expr) => {
                    let p = status.get_last_planned_position().world_pos;
                    let c = |a| p.get_coord(a).map(|v: hwa::math::Real| v.to_f64()).unwrap_or(f64::NAN);
                    let (x, y, z) = (c(hwa::CoordSel::X), c(hwa::CoordSel::Y), c(hwa::CoordSel::Z));
                    if (x - $x).abs() > 1e-3 || (y - $y).abs() > 1e-3 || (z - $z).abs() > 1e-3 {
                        hwa::error!("{}: {}: at ({}, {}, {}) instead of ({}, {}, {})", test_name, $what, x, y, z, $x, $y, $z);
                        finish_task(Err(test_name));
                        return;
                    }
                };
            }
            check!("G1 Z10\n", &["ok"]);
            at3!(70.0, 50.0, 10.0, "G1 Z10");
            check!("G18\n", &["ok"]);
            // ZX: around X75 Z10 (I5 K0), a quarter to X75 Z5
            check!("G2 X75 Z5 I5 K0\n", &["ok"]);
            at3!(75.0, 50.0, 5.0, "G18 G2 (K/I offsets)");
            check!("G3 X70 Z10 R5\n", &["ok"]);
            at3!(70.0, 50.0, 10.0, "G18 G3 R");
            // A helix: Y (normal to ZX) moves along the arc
            check!("G2 X70 Z10 Y52 I5 K0\n", &["ok"]);
            at3!(70.0, 52.0, 10.0, "G18 full circle helix");
            // The offsets of the axes out of the plane do not make a center: rejected
            check!("G2 X75 Z5 J5\n", &[ERR]);
            #[cfg(feature = "with-beziers")]
            check!("G5 I2 J5 P-2 Q5 X80 Y52\n", &[ERR]);
            at3!(70.0, 52.0, 10.0, "after the arcs rejected in G18");
            check!("G19\n", &["ok"]);
            // YZ: around Y52 Z15 (J0 K5), a quarter counter-clockwise to Y57 Z15
            check!("G3 Y57 Z15 J0 K5\n", &["ok"]);
            at3!(70.0, 57.0, 15.0, "G19 G3 (J/K offsets)");
            check!("G17\n", &["ok"]);
            check!("G2 X80 Y57 R5\n", &["ok"]);
            at3!(80.0, 57.0, 15.0, "back to G17");
        }
        // A host that does not wait for the `ok` (streaming more moves than the queue holds): the
        // moves that find the queue full wait for room, answered when queued. Never rejected (BUSY)
        //
        // The stream ends with a G92 (queued too, as a position change): it finds the queue full,
        // so it takes its last slot and its answer is deferred until a slot is freed. It must be
        // answered once: it used to get an immediate `ok` besides the deferred one (seen by the
        // M400 below). G92 to the current position, so that it does not change the scenario
        {
            use printhor_hwi_native::test_hooks;
            const MOVES: usize = 30;
            const N: usize = MOVES + 1;
            let mut stream = alloc::string::String::new();
            for i in 0..MOVES {
                stream.push_str(if i % 2 == 0 { "G0 X70 Y40\n" } else { "G0 X70 Y50\n" });
            }
            stream.push_str("G92 X70 Y50\n");
            test_hooks::serial_port_1_capture_start();
            test_hooks::serial_port_1_input(stream.as_bytes()).await;
            let deadline = embassy_time::Instant::now() + Duration::from_secs(60);
            while embassy_time::Instant::now() < deadline
                && test_hooks::serial_port_1_captured().lines().filter(|l| l.starts_with("ok")).count() < N
            {
                embassy_time::Timer::after(Duration::from_millis(5)).await;
            }
            embassy_time::Timer::after(RESPONSE_GRACE).await;
            let out = test_hooks::serial_port_1_capture_stop();
            let oks = out.lines().filter(|l| l.starts_with("ok")).count();
            if oks != N || out.contains("rror") {
                hwa::error!("{}: {} streamed commands answered {:?}", test_name, N, out.as_str());
                finish_task(Err(test_name));
                return;
            }
        }
        // M400 is answered when the queue is empty: a late (duplicated) answer of the stream shows
        // up before it. Captured until the motion is idle, so that such an answer is not taken for
        // the one of M400 (whose own `ok` would then leak into the next command)
        {
            use printhor_hwi_native::test_hooks;
            test_hooks::serial_port_1_capture_start();
            test_hooks::serial_port_1_input(b"M400\n").await;
            let idle = embassy_time::with_timeout(Duration::from_secs(60), processor.wait_for_motion_idle()).await;
            let deadline = embassy_time::Instant::now() + Duration::from_secs(5);
            while embassy_time::Instant::now() < deadline && !test_hooks::serial_port_1_captured().contains("ok") {
                embassy_time::Timer::after(Duration::from_millis(5)).await;
            }
            embassy_time::Timer::after(RESPONSE_GRACE).await;
            let out = test_hooks::serial_port_1_capture_stop();
            if idle.is_err() || out.lines().filter(|l| l.starts_with("ok")).count() != 1 {
                hwa::error!("{}: M400 after the stream answered {:?} (idle: {})", test_name, out.as_str(), idle.is_ok());
                finish_task(Err(test_name));
                return;
            }
        }
        at!(70.0, 50.0, "after streaming more moves than the queue holds");

        // Extrusion modes: M83 relative E, M82 absolute E, G92 E sets the logical E
        #[cfg(all(feature = "with-e-axis", feature = "with-hot-end"))]
        {
            let e = |status: &hwa::controllers::MotionStatus| status.get_logical_e().to_f64();
            check!("M302 P1\n", &["ok"]);
            check!("G92 E0\n", &["ok"]);
            check!("M83\n", &["ok"]);
            if !status.is_e_relative() {
                hwa::error!("{}: M83 did not set relative E", test_name);
                finish_task(Err(test_name));
                return;
            }
            check!("G2 X60 Y50 R5 E1.5\n", &["ok"]);
            check!("G1 X70 Y50 E0.5\n", &["ok"]);
            if (e(&status) - 2.0).abs() > 1e-3 {
                hwa::error!("{}: relative E is {} instead of 2", test_name, e(&status));
                finish_task(Err(test_name));
                return;
            }
            check!("M82\n", &["ok"]);
            check!("G3 X60 Y50 R5 E3\n", &["ok"]);
            if status.is_e_relative() || (e(&status) - 3.0).abs() > 1e-3 {
                hwa::error!("{}: absolute E is {} instead of 3", test_name, e(&status));
                finish_task(Err(test_name));
                return;
            }
            check!("G92 E0\n", &["ok"]);
            if e(&status).abs() > 1e-3 {
                hwa::error!("{}: G92 E0 left E at {}", test_name, e(&status));
                finish_task(Err(test_name));
                return;
            }
            check!("M302 P0\n", &["ok"]);
        }
        end_test(test_name);
    }

    // Path accuracy of the curves: every position the motors actually reach (the step lattice,
    // as pulsed by the step plan executor) must be less than the chordal tolerance of the board
    // (`HwiContract::ARC_CHORD_TOLERANCE_STEPS`) + 0.8 steps away from the ideal curve (not from the
    // linear segments that approximate it): one step with the default tolerance (0.2). And the curve must end exactly at the lattice point of its
    // target.
    //
    // Both criteria must hold: the Euclidean distance to the curve, and the per-motor (Chebyshev)
    // one, i.e. there is a point of the ideal curve that no motor is that far away from.
    // The error budget: chordal tolerance + step lattice (√½ step Euclidean, ½ step per axis). It
    // relies on the interpolator following the ideal segments, not segments shifted to the step
    // the previous one ended at (see `MicroSegmentInterpolator::new_with_start_offset`).
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-port-1",
        feature = "with-motion",
        feature = "with-arcs",
        feature = "with-beziers",
        feature = "with-x-axis",
        feature = "with-y-axis",
        not(feature = "with-motion-core-xy-kinematics"),
        not(feature = "with-motion-delta-kinematics"),
        not(feature = "with-motion-anthropomorphic-kinematics")
    ))]
    {
        let test_name = "T29 [Arc and Bezier path accuracy below one step]";
        begin_test(test_name);
        use embassy_time::Duration;
        use hwa::controllers::step_trace;

        macro_rules! fail {
            ($($arg:tt)*) => {{
                hwa::error!("{}: {}", test_name, alloc::format!($($arg)*));
                finish_task(Err(test_name));
                return;
            }};
        }
        macro_rules! send {
            ($line:expr) => {
                let out = serial_until($line, "ok", Duration::from_secs(60)).await;
                if out.lines().filter(|l| l.starts_with("ok")).count() != 1 || out.contains(ERR) {
                    fail!("{:?} answered {:?}", $line, out);
                }
            };
        }

        /// Ideal curve as a function of a parameter in [0, 1]
        enum Curve {
            /// Center, radius, start angle and signed angular travel
            Arc { cx: f64, cy: f64, r: f64, a0: f64, sweep: f64 },
            /// Control points
            Bezier([(f64, f64); 4]),
        }
        impl Curve {
            fn at(&self, u: f64) -> (f64, f64) {
                match self {
                    Curve::Arc { cx, cy, r, a0, sweep } => {
                        let a = a0 + sweep * u;
                        (cx + r * a.cos(), cy + r * a.sin())
                    }
                    Curve::Bezier(p) => {
                        let v = 1.0 - u;
                        let (b0, b1, b2, b3) = (v * v * v, 3.0 * v * v * u, 3.0 * v * u * u, u * u * u);
                        (
                            b0 * p[0].0 + b1 * p[1].0 + b2 * p[2].0 + b3 * p[3].0,
                            b0 * p[0].1 + b1 * p[1].1 + b2 * p[2].1 + b3 * p[3].1,
                        )
                    }
                }
            }
            fn length_bound(&self) -> f64 {
                match self {
                    Curve::Arc { r, sweep, .. } => (r * sweep).abs(),
                    Curve::Bezier(p) => (0..3)
                        .map(|i| ((p[i + 1].0 - p[i].0).powi(2) + (p[i + 1].1 - p[i].1).powi(2)).sqrt())
                        .sum(),
                }
            }
        }
        fn seg_dist(p: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
            let (abx, aby) = (b.0 - a.0, b.1 - a.1);
            let l2 = abx * abx + aby * aby;
            let t = if l2 > 0.0 {
                (((p.0 - a.0) * abx + (p.1 - a.1) * aby) / l2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            ((p.0 - a.0 - t * abx).powi(2) + (p.1 - a.1 - t * aby).powi(2)).sqrt()
        }

        let spm = processor.motion_planner.motion_config().get_steps_per_space_unit_as_vector();
        let spm_x = spm.get_coord(hwa::CoordSel::X).map(|v| v.to_f64()).unwrap_or(f64::NAN);
        let spm_y = spm.get_coord(hwa::CoordSel::Y).map(|v| v.to_f64()).unwrap_or(f64::NAN);
        if !(spm_x > 0.0 && spm_y > 0.0) {
            fail!("invalid steps per unit: {} {}", spm_x, spm_y);
        }
        // One step: the largest of both axes (the tolerance must hold for each of them)
        let step = (1.0 / spm_x).max(1.0 / spm_y);
        // The deviation allowed, in steps: the chordal tolerance plus the step lattice
        let bound = hwa::Contract::ARC_CHORD_TOLERANCE_STEPS as f64 + 0.8;
        hwa::info!(
            "{}: steps/unit X={} Y={} (1 step = {} units), chordal tolerance {} steps, bound {:.2} steps",
            test_name, spm_x, spm_y, step, hwa::Contract::ARC_CHORD_TOLERANCE_STEPS, bound
        );

        #[cfg(feature = "with-ps-on")]
        send!("M80\n");
        let out = serial_until("G28\n", "ok", Duration::from_secs(30)).await;
        if !out.lines().any(|l| l.starts_with("ok")) {
            fail!("G28 failed: {:?}", out);
        }
        send!("G90\n");
        // The path itself: input shaping smooths it by design (each axis follows a weighted sum of
        // its delayed path), so it is measured without it. Applied from the next stop: at rest here
        #[cfg(feature = "with-input-shaping")]
        let shaping = processor.motion_planner.motion_config().get_input_shaping();
        #[cfg(feature = "with-input-shaping")]
        send!("M593 F0\n");

        // (description, start point, command, ideal curve)
        let pi = core::f64::consts::PI;
        let cases: [(&str, (f64, f64), &str, Curve); 7] = [
            // Reference: a straight line has no chordal error at all
            ("G1 diagonal line", (50.0, 50.0), "G1 X80 Y71 F3000\n",
                Curve::Bezier([(50.0, 50.0), (60.0, 57.0), (70.0, 64.0), (80.0, 71.0)])),
            ("G2 half circle R5", (50.0, 50.0), "G2 X60 Y50 I5 J0 F3000\n",
                Curve::Arc { cx: 55.0, cy: 50.0, r: 5.0, a0: pi, sweep: -pi }),
            ("G3 half circle R5", (50.0, 50.0), "G3 X60 Y50 I5 J0 F3000\n",
                Curve::Arc { cx: 55.0, cy: 50.0, r: 5.0, a0: pi, sweep: pi }),
            ("G2 full circle R2", (50.0, 50.0), "G2 X50 Y50 I2 J0 F1200\n",
                Curve::Arc { cx: 52.0, cy: 50.0, r: 2.0, a0: pi, sweep: -2.0 * pi }),
            ("G2 quarter R30", (50.0, 50.0), "G2 X80 Y80 I30 J0 F3000\n",
                Curve::Arc { cx: 80.0, cy: 50.0, r: 30.0, a0: pi, sweep: -pi / 2.0 }),
            ("G5 S-curve", (50.0, 50.0), "G5 I10 J15 P-10 Q15 X80 Y50 F3000\n",
                Curve::Bezier([(50.0, 50.0), (60.0, 65.0), (70.0, 65.0), (80.0, 50.0)])),
            ("G5 tight loop", (50.0, 50.0), "G5 I20 J20 P20 Q-20 X52 Y50 F1200\n",
                Curve::Bezier([(50.0, 50.0), (70.0, 70.0), (72.0, 30.0), (52.0, 50.0)])),
        ];

        let mut report = alloc::vec::Vec::new();
        for (what, start, cmd, curve) in cases.iter() {
            send!(alloc::format!("G1 X{} Y{} F3000\n", start.0, start.1).as_str());
            send!("M400\n");
            let origin = step_trace::start();
            send!(*cmd);
            send!("M400\n");
            let reached = step_trace::stop();
            if reached.is_empty() {
                fail!("{}: no step was performed", what);
            }
            if reached.iter().any(|p| p[2] != origin[2]) {
                fail!("{}: Z moved", what);
            }
            let to_world = |p: &step_trace::Steps| {
                (
                    start.0 + (p[0] - origin[0]) as f64 / spm_x,
                    start.1 + (p[1] - origin[1]) as f64 / spm_y,
                )
            };

            // The ideal curve, densely sampled (spacing << 1 step: the chordal error of this
            // polyline is ~1e-9 units, negligible against the tolerance)
            let n = ((curve.length_bound() / (step / 50.0)).ceil() as usize).max(1000);
            let samples: alloc::vec::Vec<(f64, f64)> =
                (0..=n).map(|i| curve.at(i as f64 / n as f64)).collect();
            // The motors progress along the curve: search near the last match first
            let window = ((4.0 * step / (curve.length_bound() / n as f64)).ceil() as usize).max(64);
            let mut last = 0usize;
            let mut worst = (0.0f64, (0.0, 0.0));
            // Worst per-axis deviation, in steps
            let mut worst_axis = (0.0f64, (0.0, 0.0));
            for p in reached.iter() {
                let w = to_world(p);
                let nearest = |lo: usize, hi: usize| {
                    (lo..hi)
                        .map(|i| (seg_dist(w, samples[i], samples[i + 1]), i))
                        .fold((f64::INFINITY, 0usize), |a, b| if b.0 < a.0 { b } else { a })
                };
                let (mut d, mut i) = nearest(last.saturating_sub(window), (last + window).min(n));
                if d >= step {
                    // Not close to the expected place: check the whole curve
                    (d, i) = nearest(0, n);
                }
                last = i;
                if d > worst.0 {
                    worst = (d, w);
                }
                // Per-axis: the curve point (near the Euclidean one) minimizing the largest axis
                // error. The sample spacing (step/50) bounds the discretization error to 0.01 step
                let axis = (i.saturating_sub(window)..=(i + window).min(n))
                    .map(|k| ((w.0 - samples[k].0) * spm_x).abs().max(((w.1 - samples[k].1) * spm_y).abs()))
                    .fold(f64::INFINITY, f64::min);
                if axis > worst_axis.0 {
                    worst_axis = (axis, w);
                }
            }
            let end = to_world(reached.last().unwrap());
            let target = curve.at(1.0);
            let end_err = ((end.0 - target.0) * spm_x).abs().max(((end.1 - target.1) * spm_y).abs());
            hwa::info!(
                "{}: {}: {} positions, max per-axis deviation {:.3} steps at ({:.4}, {:.4}), Euclidean {:.3} steps, end error {:.3} steps",
                test_name, what, reached.len(), worst_axis.0, worst_axis.1 .0, worst_axis.1 .1, worst.0 / step, end_err
            );
            report.push((*what, worst.0 / step, worst_axis.0, end_err));
        }
        let failed: alloc::vec::Vec<_> = report
            .iter()
            .filter(|(_, euclidean, axis, end)| !(*euclidean < bound) || !(*axis < bound) || !(*end <= 0.5))
            .collect();
        if !failed.is_empty() {
            fail!(
                "deviation >= {:.2} steps (or wrong end point) [case, Euclidean, per-axis, end]: {:?}",
                bound, failed
            );
        }
        #[cfg(feature = "with-input-shaping")]
        processor.motion_planner.motion_config().set_input_shaping(shaping);
        end_test(test_name);
    }

    // The host protocol over the simulated USB serial port: a host connects to the Unix socket of
    // the simulator, as OctoPrint or Pronterface do over USB.
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-usb",
        feature = "with-serial-port-1"
    ))]
    {
        let test_name = "T23 [USB host protocol]";
        begin_test(test_name);
        use embassy_time::{Duration, Timer};
        use printhor_hwi_native::test_hooks::{self, UsbHostClient};
        let wait = Duration::from_secs(5);
        macro_rules! fail {
            ($what:expr, $out:expr) => {{
                hwa::error!("{}: {}: {:?}", test_name, $what, $out);
                finish_task(Err(test_name));
                return;
            }};
        }
        let mut host = match UsbHostClient::connect().await {
            Ok(host) => host,
            Err(_e) => fail!("unable to connect to the USB socket", alloc::format!("{:?}", _e)),
        };
        let checksummed = with_checksum("N7 M114");
        let bad_numbered = with_checksum("N8 G1 X1.2.3");
        // The last field of the M115 identification line (`UUID:` in the Marlin protocol)
        let uuid = if cfg!(feature = "marlin-compat") { " UUID:" } else { "MACHINE_UUID" };
        // (line, text the response must contain, text it must not contain)
        let cases: [(&str, &[&str], &[&str]); 8] = [
            // Longer than a USB packet (64 bytes): it must arrive complete
            ("M115\n", &["FIRMWARE_NAME", uuid], &[]),
            ("M105\n", &["ok T:"], &[]),
            ("M114\r\n", &["X:", "Count:"], &[]),
            (checksummed.as_str(), &["X:"], &[]),
            // A wrong checksum asks to resend the line after the last accepted one
            ("N8 M114*1\n", &["Error:checksum mismatch, Last Line: 7", "Resend: 8"], &["X:"]),
            // A numbered line that can not be parsed asks to resend it too
            (bad_numbered.as_str(), &[ERR, "Resend: 8"], &[]),
            ("M9999\n", &["M9999", NOT_IMPLEMENTED], &[]),
            ("G1 X1.2.3\n", &[ERR], &[]),
        ];
        for (line, must, must_not) in cases {
            expect_err_if(line, must);
            let out = host.exchange(line, "ok", wait).await;
            let oks = out.lines().filter(|l| l.starts_with("ok")).count();
            if oks != 1
                || !must.iter().all(|m| out.contains(m))
                || must_not.iter().any(|m| out.contains(m))
            {
                fail!(alloc::format!("{:?} answered", line), out);
            }
        }
        // An empty line gets no response
        let out = host.exchange("\n", "ok", Duration::from_millis(500)).await;
        if !out.is_empty() {
            fail!("an empty line got a response", out);
        }
        // The response goes to the channel of the request only
        test_hooks::serial_port_1_capture_start();
        let out = host.exchange("M105\n", "ok", wait).await;
        let port1 = test_hooks::serial_port_1_capture_stop();
        if !out.contains("ok T:") || !port1.is_empty() {
            fail!("M105 over USB was answered on another channel", port1);
        }
        // The firmware drops a closed connection and accepts a new host
        expect_err("the host closes the USB connection: the simulator reports the EOF");
        host.close();
        Timer::after(Duration::from_millis(300)).await;
        let mut host = match UsbHostClient::connect().await {
            Ok(host) => host,
            Err(_e) => fail!("unable to reconnect to the USB socket", alloc::format!("{:?}", _e)),
        };
        let out = host.exchange("M105\n", "ok", wait).await;
        if !out.contains("ok T:") {
            fail!("no response after reconnecting", out);
        }
        expect_err("the host closes the USB connection: the simulator reports the EOF");
        host.close();
        // The firmware notices the closed connection asynchronously: within this scenario
        Timer::after(Duration::from_millis(200)).await;
        end_test(test_name);
    }

    // Stepper error paths: an abort (M410) with queued moves, a dwell and a homing: the homing
    // discarded before it moved keeps the position. (A homing stopped while it runs, or whose
    // end-stops never trigger: T24g.)
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-port-1",
        feature = "with-motion",
        feature = "with-x-axis",
        not(feature = "with-motion-anthropomorphic-kinematics")
    ))]
    {
        let test_name = "T24 [Stepper abort with queued motion]";
        begin_test(test_name);
        use embassy_time::{Duration, Timer};
        use printhor_hwi_native::test_hooks;
        macro_rules! fail {
            ($what:expr, $out:expr) => {{
                hwa::error!("{}: {}: {:?}", test_name, $what, $out);
                finish_task(Err(test_name));
                return;
            }};
        }
        let status = processor.motion_planner.motion_status().clone();
        let x_of = |p: hwa::controllers::Position| {
            p.world_pos.get_coord(hwa::CoordSel::X).map(|v| v.to_f64()).unwrap_or(f64::NAN)
        };
        #[cfg(feature = "with-ps-on")]
        let _ = serial_until("M80\n", "ok", Duration::from_secs(5)).await;
        let out = serial_until("G28\n", "ok", Duration::from_secs(30)).await;
        if !out.lines().any(|l| l.starts_with("ok")) {
            fail!("G28 failed", out);
        }

        // Queue two long moves, a dwell and a homing, then abort while the first one runs
        test_hooks::serial_port_1_capture_start();
        test_hooks::serial_port_1_input(b"G1 X100 F600\nG1 X0 F600\nG4 P5000\nG28\n").await;
        Timer::after(Duration::from_millis(1500)).await;
        expect_err("M410 aborts the queued motion and the pending homing");
        let out = serial_until("M410\n", "ok", Duration::from_secs(10)).await;
        if !out.contains("ok") {
            fail!("M410 failed", out);
        }
        // The motion stops for good: the position does not change any more...
        Timer::after(Duration::from_millis(500)).await;
        let x_stop = x_of(status.get_current_position());
        // At F600 a motion that did not stop would advance ~10 mm in this time
        Timer::after(Duration::from_secs(1)).await;
        let x_later = x_of(status.get_current_position());
        if (x_later - x_stop).abs() > 1e-3 || event_bus.has_flags(EventFlags::MOVING).await {
            fail!("the motion did not stop", alloc::format!("{} -> {}", x_stop, x_later));
        }
        // ... it stopped in the middle of the first move, and the plan continues from there
        if !(x_stop > 0.0 && x_stop < 100.0) {
            fail!("unexpected position after M410", x_stop);
        }
        if (x_of(status.get_last_planned_position()) - x_stop).abs() > 1e-3 {
            fail!("the planned position is not the stop position", x_of(status.get_last_planned_position()));
        }
        let out = serial_until("G1 X10 F3000\n", "ok", Duration::from_secs(10)).await;
        if !out.contains("ok") || (x_of(status.get_last_planned_position()) - 10.0).abs() > 1e-3 {
            fail!("the machine does not move after M410", out);
        }

        end_test(test_name);
    }

    // A stop (M410) of a host while the control task waits for a slot of a full motion queue (a
    // host that does not wait for the `ok`, the segments of an arc): it acts at once (it is read
    // while the command waits), and the move that waited is discarded instead of moving once the
    // stop freed the queue (as Marlin). The line read meanwhile runs after it. (2026-12-10: the
    // control task waited for a slot for 22 minutes, M410 unread, the laser on)
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-usb",
        feature = "with-serial-port-1",
        feature = "with-motion",
        feature = "with-x-axis",
        not(feature = "with-motion-anthropomorphic-kinematics")
    ))]
    {
        let test_name = "T24b [M410 while waiting for a slot]";
        begin_test(test_name);
        use embassy_time::{Duration, Instant, Timer};
        use printhor_hwi_native::test_hooks::{self, UsbHostClient};
        macro_rules! fail {
            ($what:expr, $out:expr) => {{
                hwa::error!("{}: {}: {:?}", test_name, $what, $out);
                finish_task(Err(test_name));
                return;
            }};
        }
        let status = processor.motion_planner.motion_status().clone();
        let x_of = |p: hwa::controllers::Position| {
            p.world_pos.get_coord(hwa::CoordSel::X).map(|v| v.to_f64()).unwrap_or(f64::NAN)
        };
        #[cfg(feature = "with-ps-on")]
        let _ = serial_until("M80\n", "ok", Duration::from_secs(5)).await;
        let out = serial_until("G28\n", "ok", Duration::from_secs(30)).await;
        if !out.lines().any(|l| l.starts_with("ok")) {
            fail!("G28 failed", out);
        }
        // The queue filled with long moves (10 s each), one more that waits for a slot (to X77),
        // and a line read while it waits (to X50, quick)
        let size = <hwa::Contract as hwa::HwiContract>::SEGMENT_QUEUE_SIZE as usize;
        let mut lines = alloc::string::String::from("G1 X100 F600\n");
        for k in 1..size {
            lines.push_str(if k % 2 == 1 { "G1 X0\n" } else { "G1 X100\n" });
        }
        lines.push_str("G1 X77\nG1 X50 F3000\n");
        test_hooks::serial_port_1_capture_start();
        test_hooks::serial_port_1_input(lines.as_bytes()).await;
        Timer::after(Duration::from_millis(1500)).await;
        let mut host = match UsbHostClient::connect().await {
            Ok(host) => host,
            Err(_e) => fail!("unable to connect to the USB socket", alloc::format!("{:?}", _e)),
        };
        expect_err("M410 aborts the queued motion and discards the move waiting for a slot");
        let asked = Instant::now();
        let out = host.exchange("M410\n", "ok", Duration::from_secs(3)).await;
        if !out.lines().any(|l| l.starts_with("ok")) {
            fail!("M410 not answered while a move waits for a slot", out);
        }
        hwa::info!("{}: M410 answered in {} ms", test_name, asked.elapsed().as_millis());
        // The head stops, then goes to X50 (the line read meanwhile), never to X77 (the move that
        // waited): x never beyond 50
        let mut x_max = f64::MIN;
        let deadline = Instant::now() + Duration::from_secs(4);
        while Instant::now() < deadline {
            x_max = x_max.max(x_of(status.get_current_position()));
            Timer::after(Duration::from_millis(20)).await;
        }
        let x_end = x_of(status.get_current_position());
        let port1 = test_hooks::serial_port_1_capture_stop();
        host.close();
        // With the motion core the line read meanwhile was already built and answered (the inbox of
        // the motion core: one move more in flight), so the stop discards it as a queued one: the
        // head stays where it stopped, never at X77 nor X50
        #[cfg(not(feature = "with-motion-core"))]
        let discarded = x_max <= 50.0 + 1e-3 && (x_end - 50.0).abs() <= 1e-3;
        #[cfg(feature = "with-motion-core")]
        let discarded = (x_max - x_end).abs() <= 1e-3 && x_end < 50.0;
        if !discarded || event_bus.has_flags(EventFlags::MOVING).await {
            fail!("the move that waited for a slot was not discarded", alloc::format!("x max {} end {}: {}", x_max, x_end, port1));
        }
        // Every line of port 1 answered: the moves queued, the one discarded, the one read meanwhile
        let oks = port1.lines().filter(|l| l.starts_with("ok")).count();
        if oks != size + 2 {
            fail!(alloc::format!("{} answers for {} lines", oks, size + 2), port1);
        }
        end_test(test_name);
    }

    // The emergency stop (M112) of a host while the control task waits for a slot of a full queue:
    // it acts at once, as M410 (T24b), and halts. The move that waited is discarded, the line read
    // meanwhile refused (the position is lost), until M999 and a homing
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-usb",
        feature = "with-serial-port-1",
        feature = "with-motion",
        feature = "with-x-axis",
        not(feature = "with-motion-anthropomorphic-kinematics")
    ))]
    {
        let test_name = "T24c [M112 while waiting for a slot]";
        begin_test(test_name);
        use embassy_time::{Duration, Instant, Timer};
        use printhor_hwi_native::test_hooks::{self, UsbHostClient};
        macro_rules! fail {
            ($what:expr, $out:expr) => {{
                hwa::error!("{}: {}: {:?}", test_name, $what, $out);
                finish_task(Err(test_name));
                return;
            }};
        }
        let status = processor.motion_planner.motion_status().clone();
        let x_of = |p: hwa::controllers::Position| {
            p.world_pos.get_coord(hwa::CoordSel::X).map(|v| v.to_f64()).unwrap_or(f64::NAN)
        };
        #[cfg(feature = "with-ps-on")]
        let _ = serial_until("M80\n", "ok", Duration::from_secs(5)).await;
        let out = serial_until("G28\n", "ok", Duration::from_secs(30)).await;
        if !out.lines().any(|l| l.starts_with("ok")) {
            fail!("G28 failed", out);
        }
        // As T24b: the queue full of long moves, one more that waits (to X77), one read meanwhile
        let size = <hwa::Contract as hwa::HwiContract>::SEGMENT_QUEUE_SIZE as usize;
        let mut lines = alloc::string::String::from("G1 X100 F600\n");
        for k in 1..size {
            lines.push_str(if k % 2 == 1 { "G1 X0\n" } else { "G1 X100\n" });
        }
        lines.push_str("G1 X77\nG1 X50 F3000\n");
        test_hooks::serial_port_1_capture_start();
        test_hooks::serial_port_1_input(lines.as_bytes()).await;
        Timer::after(Duration::from_millis(1500)).await;
        let mut host = match UsbHostClient::connect().await {
            Ok(host) => host,
            Err(_e) => fail!("unable to connect to the USB socket", alloc::format!("{:?}", _e)),
        };
        expect_err("M112 halts the machine while a move waits for a slot; the line read meanwhile is refused");
        let asked = Instant::now();
        let out = host.exchange("M112\n", "ok", Duration::from_secs(3)).await;
        if !out.lines().any(|l| l.starts_with("ok")) {
            fail!("M112 not answered while a move waits for a slot", out);
        }
        hwa::info!("{}: M112 answered in {} ms", test_name, asked.elapsed().as_millis());
        if !event_bus.has_flags(EventFlags::SYS_ALARM).await {
            fail!("M112 did not raise SYS_ALARM", out);
        }
        // The head stops for good: neither the move that waited nor the line read meanwhile move it
        Timer::after(Duration::from_millis(300)).await;
        let x_stop = x_of(status.get_current_position());
        let deadline = Instant::now() + Duration::from_secs(2);
        let mut x_drift = 0.0f64;
        while Instant::now() < deadline {
            x_drift = x_drift.max((x_of(status.get_current_position()) - x_stop).abs());
            Timer::after(Duration::from_millis(20)).await;
        }
        let port1 = test_hooks::serial_port_1_capture_stop();
        if x_drift > 1e-3 || event_bus.has_flags(EventFlags::MOVING).await {
            fail!("the head moved after M112", alloc::format!("x {} drift {}: {}", x_stop, x_drift, port1));
        }
        // Every line of port 1 answered: the line read meanwhile refused (the machine is halted)
        let oks = port1.lines().filter(|l| l.starts_with("ok")).count();
        if oks != size + 2 || !port1.contains("halted") {
            fail!(alloc::format!("{} answers for {} lines, the last one refused", oks, size + 2), port1);
        }
        // M999 and a homing: the machine moves again
        let out = host.exchange("M999\n", "ok", Duration::from_secs(3)).await;
        host.close();
        if !out.lines().any(|l| l.starts_with("ok")) || event_bus.has_flags(EventFlags::SYS_ALARM).await {
            fail!("M999 did not clear the alarm", out);
        }
        let out = serial_until("G28\n", "ok", Duration::from_secs(30)).await;
        if !out.lines().any(|l| l.starts_with("ok")) {
            fail!("G28 failed after M999", out);
        }
        let out = serial_oks("G1 X10 F3000\nM400\n", 2, Duration::from_secs(10)).await;
        if (x_of(status.get_current_position()) - 10.0).abs() > 1e-3 {
            fail!("the machine does not move after M999", out);
        }
        end_test(test_name);
    }

    // A stop (M410) of a host with a wait for the motion pending (M400, a deferred wait: the control
    // task reads on, the moves after it are queued): the wait is answered with the stop, at once,
    // not when the move it waited for would have ended, and the moves queued after it are discarded
    // with the rest (as Marlin). The machine moves again afterwards
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-usb",
        feature = "with-serial-port-1",
        feature = "with-motion",
        feature = "with-x-axis",
        not(feature = "with-motion-anthropomorphic-kinematics")
    ))]
    {
        let test_name = "T24d [M410 with a wait for the motion pending]";
        begin_test(test_name);
        use embassy_time::{Duration, Instant, Timer};
        use printhor_hwi_native::test_hooks::{self, UsbHostClient};
        macro_rules! fail {
            ($what:expr, $out:expr) => {{
                hwa::error!("{}: {}: {:?}", test_name, $what, $out);
                finish_task(Err(test_name));
                return;
            }};
        }
        let status = processor.motion_planner.motion_status().clone();
        let x_of = |p: hwa::controllers::Position| {
            p.world_pos.get_coord(hwa::CoordSel::X).map(|v| v.to_f64()).unwrap_or(f64::NAN)
        };
        #[cfg(feature = "with-ps-on")]
        let _ = serial_until("M80\n", "ok", Duration::from_secs(5)).await;
        let out = serial_until("G28\n", "ok", Duration::from_secs(30)).await;
        if !out.lines().any(|l| l.starts_with("ok")) {
            fail!("G28 failed", out);
        }
        // A long move (10 s), the wait for it, and a move queued after it
        test_hooks::serial_port_1_capture_start();
        test_hooks::serial_port_1_input(b"G1 X100 F600\nM400\nG1 X20 F3000\n").await;
        Timer::after(Duration::from_millis(1500)).await;
        let mut host = match UsbHostClient::connect().await {
            Ok(host) => host,
            Err(_e) => fail!("unable to connect to the USB socket", alloc::format!("{:?}", _e)),
        };
        expect_err("M410 aborts the move that M400 waits for and the move queued after it");
        let asked = Instant::now();
        let out = host.exchange("M410\n", "ok", Duration::from_secs(3)).await;
        host.close();
        if !out.lines().any(|l| l.starts_with("ok")) {
            fail!("M410 not answered with a wait pending", out);
        }
        // Every line of port 1 answered (M400 the last one, once the motion stopped), far before
        // the move would have ended (~8 s later)
        let oks = || test_hooks::serial_port_1_captured().lines().filter(|l| l.starts_with("ok")).count();
        let deadline = Instant::now() + Duration::from_secs(3);
        while oks() < 3 && Instant::now() < deadline {
            Timer::after(Duration::from_millis(5)).await;
        }
        if oks() < 3 {
            fail!("M400 still waits after M410", test_hooks::serial_port_1_capture_stop());
        }
        hwa::info!("{}: M400 answered {} ms after M410", test_name, asked.elapsed().as_millis());
        // The head stays where it stopped: the move queued after M400 was discarded with the rest
        let x_stop = x_of(status.get_current_position());
        let mut x_drift = 0.0f64;
        let deadline = Instant::now() + Duration::from_secs(2);
        while Instant::now() < deadline {
            x_drift = x_drift.max((x_of(status.get_current_position()) - x_stop).abs());
            Timer::after(Duration::from_millis(20)).await;
        }
        let port1 = test_hooks::serial_port_1_capture_stop();
        if x_drift > 1e-3 || !(x_stop > 0.0 && x_stop < 100.0) || event_bus.has_flags(EventFlags::MOVING).await {
            fail!("a move queued before M410 ran", alloc::format!("x {} drift {}: {}", x_stop, x_drift, port1));
        }
        // The machine moves again
        let out = serial_oks("G1 X20 F3000\nM400\n", 2, Duration::from_secs(10)).await;
        if (x_of(status.get_current_position()) - 20.0).abs() > 1e-3 {
            fail!("the machine does not move after M410", out);
        }
        end_test(test_name);
    }

    // The line of another host while the control task waits for a slot: it waits for its turn (it
    // is neither lost nor run in the middle of the command), and its channel is read again
    // afterwards
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-usb",
        feature = "with-serial-port-1",
        feature = "with-motion",
        feature = "with-x-axis",
        not(feature = "with-motion-anthropomorphic-kinematics")
    ))]
    {
        let test_name = "T24e [A host's line while another waits for a slot]";
        begin_test(test_name);
        use embassy_time::{Duration, Instant, Timer};
        use printhor_hwi_native::test_hooks::{self, UsbHostClient};
        macro_rules! fail {
            ($what:expr, $out:expr) => {{
                hwa::error!("{}: {}: {:?}", test_name, $what, $out);
                finish_task(Err(test_name));
                return;
            }};
        }
        let status = processor.motion_planner.motion_status().clone();
        let x_of = |p: hwa::controllers::Position| {
            p.world_pos.get_coord(hwa::CoordSel::X).map(|v| v.to_f64()).unwrap_or(f64::NAN)
        };
        #[cfg(feature = "with-ps-on")]
        let _ = serial_until("M80\n", "ok", Duration::from_secs(5)).await;
        let out = serial_until("G28\n", "ok", Duration::from_secs(30)).await;
        if !out.lines().any(|l| l.starts_with("ok")) {
            fail!("G28 failed", out);
        }
        // The queue full: a move of ~2 s, then short ones; one more waits for the first to end
        let size = <hwa::Contract as hwa::HwiContract>::SEGMENT_QUEUE_SIZE as usize;
        let mut lines = alloc::string::String::from("G1 X60 F1800\n");
        for k in 1..size {
            lines.push_str(if k % 2 == 1 { "G1 X59\n" } else { "G1 X60\n" });
        }
        lines.push_str("G1 X30\n");
        test_hooks::serial_port_1_capture_start();
        test_hooks::serial_port_1_input(lines.as_bytes()).await;
        Timer::after(Duration::from_millis(500)).await;
        let mut host = match UsbHostClient::connect().await {
            Ok(host) => host,
            Err(_e) => fail!("unable to connect to the USB socket", alloc::format!("{:?}", _e)),
        };
        // A line that does not parse (an input event that is not a command) waits too: answered,
        // its error, in its turn
        expect_err("a line that does not parse, read while the command of another host waits");
        let out = host.exchange("G1 X1.2.3\n", "ok", Duration::from_secs(10)).await;
        if !out.contains("ParserError") || !out.lines().any(|l| l.starts_with("ok")) {
            fail!("the line that does not parse was lost while a move waited for a slot", out);
        }
        // Answered once the command of port 1 got its slot, not lost
        let asked = Instant::now();
        let out = host.exchange("M114\n", "ok", Duration::from_secs(10)).await;
        if !out.lines().any(|l| l.starts_with("ok")) || !out.contains("X:") {
            fail!("the line of another host was lost while a move waited for a slot", out);
        }
        hwa::info!("{}: M114 answered in {} ms", test_name, asked.elapsed().as_millis());
        // Every line of port 1 answered (meanwhile a line of the host waits for its turn again
        // whenever a line of port 1 waits for a slot)...
        let oks = || test_hooks::serial_port_1_captured().lines().filter(|l| l.starts_with("ok")).count();
        let deadline = Instant::now() + Duration::from_secs(20);
        while oks() < size + 1 && Instant::now() < deadline {
            Timer::after(Duration::from_millis(5)).await;
        }
        // ... the channel of the host is read again: its next line answered at once
        let asked = Instant::now();
        let out = host.exchange("M114\n", "ok", Duration::from_secs(2)).await;
        if !out.lines().any(|l| l.starts_with("ok")) || asked.elapsed().as_millis() > 1000 {
            host.close();
            fail!("the channel of the host was not read again", out);
        }
        // The head where the last line of port 1 goes, once every queued move ran: M400, as a host
        // waits (the MOVING flag drops between two moves, where a slow build can be seen; with the
        // motion core, an answered move may not even be planned yet)
        let out = host.exchange("M400\n", "ok", Duration::from_secs(20)).await;
        host.close();
        if !out.lines().any(|l| l.starts_with("ok")) {
            fail!("M400 not answered", out);
        }
        let port1 = test_hooks::serial_port_1_capture_stop();
        let x_end = x_of(status.get_current_position());
        if (x_end - 30.0).abs() > 1e-3 || port1.lines().filter(|l| l.starts_with("ok")).count() != size + 1 {
            fail!("the lines of port 1 did not all run", alloc::format!("x {}: {}", x_end, port1));
        }
        end_test(test_name);
    }

    // A stop (M410) while an arc waits for a slot: the arc is a single command of many moves, every
    // one of them not queued yet is discarded (not only the one that waited). The line read
    // meanwhile runs after it
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-usb",
        feature = "with-serial-port-1",
        feature = "with-motion",
        feature = "with-arcs",
        feature = "with-x-axis",
        feature = "with-y-axis",
        not(feature = "with-motion-anthropomorphic-kinematics")
    ))]
    {
        let test_name = "T24f [M410 discards the rest of an arc]";
        begin_test(test_name);
        use embassy_time::{Duration, Instant, Timer};
        use printhor_hwi_native::test_hooks::{self, UsbHostClient};
        macro_rules! fail {
            ($what:expr, $out:expr) => {{
                hwa::error!("{}: {}: {:?}", test_name, $what, $out);
                finish_task(Err(test_name));
                return;
            }};
        }
        let status = processor.motion_planner.motion_status().clone();
        let coord_of = |p: hwa::controllers::Position, c: hwa::CoordSel| {
            p.world_pos.get_coord(c).map(|v| v.to_f64()).unwrap_or(f64::NAN)
        };
        #[cfg(feature = "with-ps-on")]
        let _ = serial_until("M80\n", "ok", Duration::from_secs(5)).await;
        let out = serial_until("G28\n", "ok", Duration::from_secs(30)).await;
        if !out.lines().any(|l| l.starts_with("ok")) {
            fail!("G28 failed", out);
        }
        let out = serial_oks("G1 Y40 F3000\nM400\n", 2, Duration::from_secs(10)).await;
        let y0 = coord_of(status.get_current_position(), hwa::CoordSel::Y);
        if (y0 - 40.0).abs() > 1e-3 {
            fail!("the head is not at Y40", out);
        }
        // The queue full of long moves along X, then a whole circle (its moves along Y too) that
        // waits for a slot, and a line read meanwhile
        let size = <hwa::Contract as hwa::HwiContract>::SEGMENT_QUEUE_SIZE as usize;
        let mut lines = alloc::string::String::from("G1 X100 F600\n");
        for k in 1..size {
            lines.push_str(if k % 2 == 1 { "G1 X0\n" } else { "G1 X100\n" });
        }
        // Its center towards the middle of the bed, from the end of the last move (X0 or X100)
        let i = if size % 2 == 0 { 20 } else { -20 };
        lines.push_str(&alloc::format!("G2 I{} J0\nG1 X50 F3000\n", i));
        test_hooks::serial_port_1_capture_start();
        test_hooks::serial_port_1_input(lines.as_bytes()).await;
        Timer::after(Duration::from_millis(1500)).await;
        let mut host = match UsbHostClient::connect().await {
            Ok(host) => host,
            Err(_e) => fail!("unable to connect to the USB socket", alloc::format!("{:?}", _e)),
        };
        expect_err("M410 aborts the queued motion and discards the arc waiting for a slot");
        let out = host.exchange("M410\n", "ok", Duration::from_secs(3)).await;
        host.close();
        if !out.lines().any(|l| l.starts_with("ok")) {
            fail!("M410 not answered while an arc waits for a slot", out);
        }
        // Y never leaves 40: no move of the arc ran. The head ends at X50
        let mut y_drift = 0.0f64;
        let deadline = Instant::now() + Duration::from_secs(4);
        while Instant::now() < deadline {
            let y = coord_of(status.get_current_position(), hwa::CoordSel::Y);
            y_drift = y_drift.max((y - y0).abs());
            Timer::after(Duration::from_millis(20)).await;
        }
        let port1 = test_hooks::serial_port_1_capture_stop();
        let x_end = coord_of(status.get_current_position(), hwa::CoordSel::X);
        if y_drift > 1e-3 || (x_end - 50.0).abs() > 1e-3 || event_bus.has_flags(EventFlags::MOVING).await {
            fail!("a move of the arc ran after M410", alloc::format!("y drift {} x {}: {}", y_drift, x_end, port1));
        }
        let oks = port1.lines().filter(|l| l.starts_with("ok")).count();
        if oks != size + 2 {
            fail!(alloc::format!("{} answers for {} lines", oks, size + 2), port1);
        }
        // An arc after the stop is an arc: its segments are queued as the internal channel's,
        // whose moves were discarded from then on (regression: every arc, Bézier curve or move
        // split by the bed mesh after a stop went straight to its end)
        test_hooks::serial_port_1_capture_start();
        test_hooks::serial_port_1_input(b"G2 I10 J0 F3000\nM400\n").await;
        let (mut y_min, mut y_max) = (y0, y0);
        let deadline = Instant::now() + Duration::from_secs(10);
        while Instant::now() < deadline {
            let y = coord_of(status.get_current_position(), hwa::CoordSel::Y);
            (y_min, y_max) = (y_min.min(y), y_max.max(y));
            if test_hooks::serial_port_1_captured().lines().filter(|l| l.starts_with("ok")).count() >= 2 {
                break;
            }
            Timer::after(Duration::from_millis(5)).await;
        }
        let port1 = test_hooks::serial_port_1_capture_stop();
        let end = status.get_current_position();
        let (x, y) = (coord_of(end, hwa::CoordSel::X), coord_of(end, hwa::CoordSel::Y));
        if y_max - y0 < 9.0 || y0 - y_min < 9.0 || (x - 50.0).abs() > 1e-3 || (y - y0).abs() > 1e-3 {
            fail!("the circle after the stop is not a circle", alloc::format!("y {}..{} end ({}, {}): {}", y_min, y_max, x, y, port1));
        }
        end_test(test_name);
    }

    // The homing interrupted: by a stop of its host (M410, the same port) the head stops where it is,
    // with no alarm, the position lost (a move is refused until G28); by an emergency stop of another
    // host (M112) it stops and halts, until M999. A homing that never finds the end-stop (within the
    // travel of the axis) raises the alarm. The machine homes and moves again afterwards each time
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-usb",
        feature = "with-serial-port-1",
        feature = "with-motion",
        feature = "with-x-axis",
        feature = "with-y-axis",
        not(feature = "with-motion-anthropomorphic-kinematics")
    ))]
    {
        let test_name = "T24g [The homing stopped (M410, M112) or failed]";
        begin_test(test_name);
        use embassy_time::{Duration, Instant, Timer};
        use printhor_hwi_native::simulation;
        use printhor_hwi_native::test_hooks::{self, UsbHostClient};
        macro_rules! fail {
            ($what:expr, $out:expr) => {{
                hwa::error!("{}: {}: {:?}", test_name, $what, $out);
                simulation::configure_travel(None);
                finish_task(Err(test_name));
                return;
            }};
        }
        let status = processor.motion_planner.motion_status().clone();
        let x_of = |p: hwa::controllers::Position| {
            p.world_pos.get_coord(hwa::CoordSel::X).map(|v| v.to_f64()).unwrap_or(f64::NAN)
        };
        // The steps the head moved on X and Y from `from`
        let moved = |from: [i64; 3]| {
            let h = simulation::head_position();
            (h[0] - from[0]).abs() + (h[1] - from[1]).abs()
        };
        // Homes, from the middle of the bed: a homing long enough to be stopped in the middle
        macro_rules! home_from_the_middle {
            () => {{
                let out = serial_until("G28\n", "ok", Duration::from_secs(30)).await;
                if !out.lines().any(|l| l.starts_with("ok")) {
                    fail!("G28 failed", out);
                }
                let out = serial_oks("G1 X110 Y110 F6000\nM400\n", 2, Duration::from_secs(20)).await;
                if (x_of(status.get_current_position()) - 110.0).abs() > 1e-3 {
                    fail!("the head did not reach the middle", out);
                }
            }};
        }
        // The head still, for good, and where it stopped
        macro_rules! stands_still {
            ($what:expr, $out:expr) => {{
                Timer::after(Duration::from_millis(300)).await;
                let stop = simulation::head_position();
                Timer::after(Duration::from_millis(1000)).await;
                if moved(stop) != 0 || event_bus.has_flags(EventFlags::MOVING).await {
                    fail!(alloc::format!("{}: the head moves after the stop", $what), $out);
                }
            }};
        }
        // G28 sent, until the head moved `steps` on its way to the end-stops
        macro_rules! homing_under_way {
            ($steps:expr) => {{
                let from = simulation::head_position();
                test_hooks::serial_port_1_capture_start();
                test_hooks::serial_port_1_input(b"G28\n").await;
                let deadline = Instant::now() + Duration::from_secs(10);
                while moved(from) < $steps && Instant::now() < deadline {
                    Timer::after(Duration::from_millis(1)).await;
                }
                if moved(from) < $steps {
                    let out = test_hooks::serial_port_1_capture_stop();
                    fail!("the homing did not move the head", out);
                }
            }};
        }
        #[cfg(feature = "with-ps-on")]
        let _ = serial_until("M80\n", "ok", Duration::from_secs(5)).await;

        // 1. M410 of its host, in the middle of the homing
        home_from_the_middle!();
        homing_under_way!(80);
        expect_err("M410 stops the homing: aborted, the position lost");
        test_hooks::serial_port_1_input(b"M410\n").await;
        let deadline = Instant::now() + Duration::from_secs(5);
        while test_hooks::serial_port_1_captured().lines().filter(|l| l.starts_with("ok")).count() < 2
            && Instant::now() < deadline
        {
            Timer::after(Duration::from_millis(5)).await;
        }
        Timer::after(RESPONSE_GRACE).await;
        let out = test_hooks::serial_port_1_capture_stop();
        if out.lines().filter(|l| l.starts_with("ok")).count() != 2 {
            fail!("G28 and M410 not both answered", out);
        }
        stands_still!("M410", out);
        if event_bus.has_flags(EventFlags::SYS_ALARM).await {
            fail!("M410 during the homing raised the alarm (taken as an end-stop failure)", out);
        }
        expect_err("a move after the homing stopped: homing required");
        let out = serial_exchange("G1 X10 F3000\n").await;
        if !out.contains("HomingRequired") {
            fail!("a move was accepted after the homing stopped", out);
        }

        // 2. M112 of another host, in the middle of the homing: halted until M999
        home_from_the_middle!();
        homing_under_way!(80);
        let mut host = match UsbHostClient::connect().await {
            Ok(host) => host,
            Err(_e) => fail!("unable to connect to the USB socket", alloc::format!("{:?}", _e)),
        };
        expect_err("M112 stops the homing and halts");
        let out = host.exchange("M112\n", "ok", Duration::from_secs(3)).await;
        if !out.lines().any(|l| l.starts_with("ok")) {
            fail!("M112 not answered during the homing", out);
        }
        stands_still!("M112", out);
        let port1 = test_hooks::serial_port_1_capture_stop();
        if !event_bus.has_flags(EventFlags::SYS_ALARM).await {
            fail!("M112 did not raise SYS_ALARM", port1);
        }
        if port1.lines().filter(|l| l.starts_with("ok")).count() != 1 {
            fail!("G28 not answered", port1);
        }
        let out = host.exchange("M999\n", "ok", Duration::from_secs(3)).await;
        host.close();
        if !out.lines().any(|l| l.starts_with("ok")) || event_bus.has_flags(EventFlags::SYS_ALARM).await {
            fail!("M999 did not clear the alarm", out);
        }

        // 3. The end-stops out of reach (a frame far larger than the travel of the axes): the
        // homing gives up after the travel of the axis, and raises the alarm
        home_from_the_middle!();
        const FAR: i64 = 1 << 40;
        simulation::configure_travel(Some([2 * FAR, 2 * FAR, 2 * FAR]));
        simulation::configure_head([FAR, FAR, simulation::DEFAULT_HEAD_POSITION_STEPS[2]]);
        expect_err("the end-stops out of reach: the homing fails and raises the alarm");
        test_hooks::serial_port_1_capture_start();
        test_hooks::serial_port_1_input(b"G28\n").await;
        let deadline = Instant::now() + Duration::from_secs(60);
        while !event_bus.has_flags(EventFlags::SYS_ALARM).await && Instant::now() < deadline {
            Timer::after(Duration::from_millis(20)).await;
        }
        let out = test_hooks::serial_port_1_capture_stop();
        if !event_bus.has_flags(EventFlags::SYS_ALARM).await {
            fail!("a homing that never found its end-stop did not raise the alarm", out);
        }
        // The travel of an axis and its approach at most: far from the end-stop
        let h = simulation::head_position();
        if h[0].min(h[1]) < FAR / 2 {
            fail!("the homing went on past the travel of the axis", h);
        }
        simulation::configure_travel(None);
        simulation::configure_head(simulation::DEFAULT_HEAD_POSITION_STEPS);
        let out = serial_until("M999\n", "ok", Duration::from_secs(5)).await;
        if !out.lines().any(|l| l.starts_with("ok")) || event_bus.has_flags(EventFlags::SYS_ALARM).await {
            fail!("M999 did not clear the alarm of the homing", out);
        }
        let out = serial_until("G28\n", "ok", Duration::from_secs(30)).await;
        if !out.lines().any(|l| l.starts_with("ok")) {
            fail!("G28 failed once the end-stops are back", out);
        }
        let out = serial_oks("G1 X10 F3000\nM400\n", 2, Duration::from_secs(10)).await;
        if (x_of(status.get_current_position()) - 10.0).abs() > 1e-3 {
            fail!("the machine does not move after the failed homing", out);
        }
        end_test(test_name);
    }

    // A host that stops in the middle of a line (unplugged, crashed): once the control task times
    // out (30 s without input) the part read is dropped and reported (`err`), not executed, and the
    // next line starts clean instead of being glued to it
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-port-1",
        feature = "with-motion",
        not(feature = "with-motion-anthropomorphic-kinematics")
    ))]
    {
        let test_name = "T24h [A line cut off by its host]";
        begin_test(test_name);
        use embassy_time::{Duration, Instant, Timer};
        use printhor_hwi_native::test_hooks;
        macro_rules! fail {
            ($what:expr, $out:expr) => {{
                hwa::error!("{}: {}: {:?}", test_name, $what, $out);
                finish_task(Err(test_name));
                return;
            }};
        }
        expect_err("a line cut off by its host: dropped at the control timeout");
        test_hooks::serial_port_1_capture_start();
        test_hooks::serial_port_1_input(b"G4 P1").await;
        let deadline = Instant::now() + Duration::from_secs(45);
        while !test_hooks::serial_port_1_captured().contains("err") && Instant::now() < deadline {
            Timer::after(Duration::from_millis(100)).await;
        }
        Timer::after(RESPONSE_GRACE).await;
        let out = test_hooks::serial_port_1_capture_stop();
        if !out.contains("err") || out.lines().any(|l| l.starts_with("ok")) {
            fail!("the line cut off was not dropped at the timeout", out);
        }
        let out = serial_until("M115\n", "ok", Duration::from_secs(5)).await;
        if !out.contains("FIRMWARE_NAME") || out.contains(ERR) || out.lines().filter(|l| l.starts_with("ok")).count() != 1 {
            fail!("the line after the one cut off was not read alone", out);
        }
        end_test(test_name);
    }

    // Separator
    hwa::info!("##");

    // T25: the drivers disabled by the inactivity park or by M84 are enabled again by the next
    // move, even when it drives the same axes as the move before (regression: the step executor
    // kept its cached enable flags and stepped disabled drivers).
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-port-1",
        feature = "with-motion",
        feature = "with-x-axis",
        not(feature = "with-motion-anthropomorphic-kinematics")
    ))]
    {
        let test_name = "T25 [Drivers enabled again after park and M84]";
        begin_test(test_name);
        use embassy_time::{Duration, Instant, Timer};
        macro_rules! fail {
            ($what:expr, $out:expr) => {{
                hwa::error!("{}: {}: {:?}", test_name, $what, $out);
                finish_task(Err(test_name));
                return;
            }};
        }
        macro_rules! enabled_drivers {
            () => {
                processor
                    .motion_planner
                    .motion_driver()
                    .lock()
                    .await
                    .step_actuator()
                    .enabled_steppers()
            };
        }
        let status = processor.motion_planner.motion_status().clone();
        let x_of = |p: hwa::controllers::Position| {
            p.world_pos.get_coord(hwa::CoordSel::X).map(|v| v.to_f64()).unwrap_or(f64::NAN)
        };
        // Sends a move and waits until X reaches `x`. Returns the drivers enabled right then.
        macro_rules! move_x {
            ($x:expr) => {{
                let line = alloc::format!("G1 X{} F3000\n", $x);
                let out = serial_until(line.as_str(), "ok", Duration::from_secs(10)).await;
                if !out.contains("ok") {
                    fail!("move not accepted", out);
                }
                let t0 = Instant::now();
                while (x_of(status.get_current_position()) - $x as f64).abs() > 1e-3 {
                    if t0.elapsed() > Duration::from_secs(10) {
                        fail!("move not executed", x_of(status.get_current_position()));
                    }
                    Timer::after(Duration::from_millis(50)).await;
                }
                enabled_drivers!()
            }};
        }

        #[cfg(feature = "with-ps-on")]
        let _ = serial_until("M80\n", "ok", Duration::from_secs(5)).await;
        let out = serial_until("G28\n", "ok", Duration::from_secs(30)).await;
        if !out.lines().any(|l| l.starts_with("ok")) {
            fail!("G28 failed", out);
        }
        let drivers = move_x!(10);
        if !drivers.contains(hwa::CoordSel::X) {
            fail!("X driver disabled while moving", drivers);
        }

        // The inactivity park disables every driver...
        let t0 = Instant::now();
        while !enabled_drivers!().is_empty() {
            if t0.elapsed() > Duration::from_secs(20) {
                fail!("the drivers were not parked", enabled_drivers!());
            }
            Timer::after(Duration::from_millis(250)).await;
        }
        // ...and the next move on the same axis enables X again
        let drivers = move_x!(20);
        if !drivers.contains(hwa::CoordSel::X) {
            fail!("X driver not enabled again after the park", drivers);
        }

        // M84 disables them right away...
        let out = serial_until("M84\n", "ok", Duration::from_secs(10)).await;
        if !out.contains("ok") || !enabled_drivers!().is_empty() {
            fail!("M84 did not disable the drivers", (out, enabled_drivers!()));
        }
        // ...and the next move on the same axis enables X again
        let drivers = move_x!(30);
        if !drivers.contains(hwa::CoordSel::X) {
            fail!("X driver not enabled again after M84", drivers);
        }

        end_test(test_name);
    }

    // Settings persistence (M500/M501), home offsets (M206) and host line numbers (M110/Resend)
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-port-1",
        feature = "with-eeprom",
        feature = "with-hot-end",
        feature = "with-motion",
        feature = "with-x-axis",
        feature = "with-z-axis",
        not(feature = "with-motion-anthropomorphic-kinematics")
    ))]
    {
        let test_name = "T26 [Settings persistence, home offsets and line numbers]";
        begin_test(test_name);
        use embassy_time::Duration;
        macro_rules! check {
            ($line:expr, $must:expr) => {
                match serial_expect($line, $must).await {
                    Ok(out) => out,
                    Err(e) => {
                        hwa::error!("{}: {}", test_name, e.as_str());
                        finish_task(Err(test_name));
                        return;
                    }
                }
            };
        }
        macro_rules! ensure {
            ($cond:expr, $what:expr, $out:expr) => {
                if !$cond {
                    hwa::error!("{}: {}: {:?}", test_name, $what, $out);
                    finish_task(Err(test_name));
                    return;
                }
            };
        }

        // The (mocked) EEPROM starts blank: nothing to retrieve
        expect_err("M501 on a blank EEPROM: no stored settings");
        let out = serial_exchange("M501\n").await;
        ensure!(out.contains("No stored settings") && out.contains(ERR), "M501 on a blank EEPROM", out);

        // Store a few settings, reset them to the defaults and retrieve them back
        check!("M92 X81.5\n", &["ok"]);
        check!("M201 X1234\n", &["ok"]);
        check!("M206 Z-0.5\n", &["ok"]);
        check!("M205 X9.5 Y9.5\n", &["ok"]);
        check!("M301 P11 I0.5 D33\n", &["ok"]);
        #[cfg(feature = "with-volumetric-extrusion")]
        check!("M200 S0 D2.85 L4\n", &["ok"]);
        #[cfg(feature = "with-pressure-advance")]
        check!("M900 K0.07\n", &["ok"]);
        check!("M500\n", &["Settings Stored"]);
        // Storing unchanged settings is cheap (no page is rewritten) and gives the same image
        let first = check!("M500\n", &["Settings Stored"]);
        check!("M502\n", &["ok"]);
        let out = check!("M503\n", &["M92"]);
        ensure!(
            !out.contains("X81.5") && !out.contains("P11") && !out.contains("M205 X9.5"),
            "M502 did not reset the settings",
            out
        );
        #[cfg(feature = "with-volumetric-extrusion")]
        ensure!(out.contains("M200 S1 D1.75 L0.00"), "M502 did not reset the volumetric extrusion", out);
        #[cfg(feature = "with-pressure-advance")]
        ensure!(out.contains("M900 K0.5\n"), "M502 did not reset the pressure advance", out);
        let out = check!("M501\n", &["Stored settings retrieved"]);
        let crc = |s: &str| s.split("crc").nth(1).map(|c| alloc::string::String::from(c.trim()));
        ensure!(crc(first.as_str()).is_some() && crc(first.as_str()) == crc(out.as_str()), "retrieved image differs from the stored one", out);
        let out = check!("M503\n", &["M92"]);
        ensure!(
            out.contains("X81.5") && out.contains("X1234") && out.contains("M206")
                && out.contains("Z-0.5") && out.contains("M205 X9.5 Y9.5") && out.contains("M301 P11") && out.contains("D33"),
            "M501 did not restore the stored settings",
            out
        );
        // The image keeps the full steps of the motors (unlike Marlin, which stores the
        // micro-steps): a firmware with other micro-steps (here, doubled) keeps the distances
        {
            let cfg = processor.motion_planner.motion_config();
            let (micro, units) = (cfg.get_micro_steps(), cfg.get_units_per_space_magnitude());
            cfg.set_micro_steps_per_axis(micro.map_values(|_, m| Some(m * 2)));
            let out = check!("M501\n", &["Stored settings retrieved"]);
            let restored = cfg.get_units_per_space_magnitude();
            cfg.set_micro_steps_per_axis(micro);
            ensure!(restored == units, "the stored steps depend on the micro-steps", (out, units, restored));
        }
        #[cfg(feature = "with-volumetric-extrusion")]
        ensure!(out.contains("M200 S0 D2.85 L4.00"), "M501 did not restore the volumetric extrusion", out);
        #[cfg(feature = "with-volumetric-extrusion")]
        check!("M200 S1 D1.75 L0\n", &["ok"]);
        #[cfg(feature = "with-pressure-advance")]
        {
            ensure!(out.contains("M900 K0.07"), "M501 did not restore the pressure advance", out);
            check!("M900 K0\n", &["ok"]);
        }

        // M206: after homing, the logical position is the homing point plus the offset. G28
        // answers before its park (X and Y to the start of their travel, from the Z probe point)
        // ends: the commands in step with the motion (as M502 with a mesh) wait for it
        let out = serial_until("G28\n", "ok", Duration::from_secs(30)).await;
        ensure!(out.lines().any(|l| l.starts_with("ok")), "G28 failed", out);
        let out = serial_until("M400\n", "ok", Duration::from_secs(30)).await;
        ensure!(out.lines().any(|l| l.starts_with("ok")), "M400 failed", out);
        let expected = processor.motion_planner.motion_config().get_logical_homing_point();
        let homing_z = hwa::Contract::DEFAULT_WORLD_ORIGIN_WU.z.unwrap_or(math::ZERO);
        // The homing ends this high above the homing point (the bed plane), as Marlin
        let clearance = hwa::drivers::motion_driver::homing_z_clearance().to_f64();
        ensure!(
            expected.z.map(|z| (z.to_f64() - (homing_z.to_f64() - 0.5)).abs() < 1e-3) == Some(true),
            "logical homing point does not include the offset",
            expected
        );
        let world = processor.motion_planner.motion_status().get_current_position().world_pos;
        ensure!(
            world.z.map(|z| (z.to_f64() - (homing_z.to_f64() - 0.5 + clearance)).abs() < 1e-3) == Some(true),
            "M206 not applied after homing",
            world
        );
        // Restore the defaults (in memory) and home again
        check!("M502\n", &["ok"]);
        let out = serial_until("G28\n", "ok", Duration::from_secs(30)).await;
        ensure!(out.lines().any(|l| l.starts_with("ok")), "G28 failed", out);
        let out = serial_until("M400\n", "ok", Duration::from_secs(30)).await;
        ensure!(out.lines().any(|l| l.starts_with("ok")), "M400 failed", out);
        let world = processor.motion_planner.motion_status().get_current_position().world_pos;
        ensure!(
            world.z.map(|z| (z.to_f64() - (homing_z.to_f64() + clearance)).abs() < 1e-3) == Some(true),
            "M502 did not reset the home offset",
            world
        );

        // Host line numbers: M110 sets the current line, then lines must come in sequence
        check!(with_checksum("N10 M110 N10").as_str(), &["ok"]);
        check!(with_checksum("N11 M105").as_str(), &["ok T:"]);
        expect_err("N13 is out of sequence (N12 expected): resend requested");
        let out = check!(with_checksum("N13 M115").as_str(), &["Last Line: 11", "Resend: 12"]);
        ensure!(!out.contains("FIRMWARE_NAME"), "a line out of sequence was executed", out);
        // The host resends the expected line, and goes on
        check!(with_checksum("N12 M115").as_str(), &["FIRMWARE_NAME"]);
        check!(with_checksum("N13 M105").as_str(), &["ok T:"]);
        // A wrong checksum asks for the line after the last accepted one
        expect_err("N14 has a wrong checksum: resend requested");
        check!("N14 M105*1\n", &["Error:checksum mismatch, Last Line: 13", "Resend: 14"]);
        // Lines without number are not affected
        check!("M105\n", &["ok T:"]);
        check!(with_checksum("N0 M110").as_str(), &["ok"]);

        end_test(test_name);
    }

    // Separator
    hwa::info!("##");

    // T26c: home offsets (M206) shift the logical coordinates, never the machine: a move to a
    // logical position beyond an end-stop (or the end of the frame) is clipped at it (soft
    // end-stops, shifted by the offsets as Marlin's), so the axes never crash into it and lose
    // steps (a position drift that makes every later move hit the end-stops)
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-port-1",
        feature = "with-motion",
        feature = "with-x-axis",
        feature = "with-y-axis",
        not(feature = "with-motion-anthropomorphic-kinematics"),
        not(feature = "with-motion-core-xy-kinematics")
    ))]
    {
        let test_name = "T26c [Home offsets never take an axis past its end-stop]";
        begin_test(test_name);
        use embassy_time::Duration;
        use printhor_hwi_native::simulation;
        macro_rules! fail {
            ($($arg:tt)*) => {{
                hwa::error!("{}: {}", test_name, alloc::format!($($arg)*).as_str());
                finish_task(Err(test_name));
                return;
            }};
        }
        macro_rules! send {
            ($line:expr) => {{
                let out = serial_exchange_timeout($line, Duration::from_secs(60)).await;
                if !out.lines().any(|l| l.starts_with("ok")) {
                    fail!("{:?} answered {:?}", $line, out);
                }
                out
            }};
        }
        // The logical X, Y of M114
        fn logical_xy(out: &str) -> Option<(f64, f64)> {
            let value = |axis: &str| {
                out.split_whitespace()
                    .find_map(|w| w.strip_prefix(axis))
                    .and_then(|v| v.parse::<f64>().ok())
            };
            Some((value("X:")?, value("Y:")?))
        }
        let spm = processor.motion_planner.motion_config().get_steps_per_space_unit_as_vector();
        let spm_x = spm.x.map(|v| v.to_f64()).unwrap_or(0.0);
        let spm_y = spm.y.map(|v| v.to_f64()).unwrap_or(0.0);
        let size = processor.motion_planner.motion_config().get_machine_bounds();
        let size_x = size.x.map(|v| v.to_f64()).unwrap_or(0.0);
        let size_y = size.y.map(|v| v.to_f64()).unwrap_or(0.0);

        #[cfg(feature = "with-ps-on")]
        send!("M80\n");
        let out = serial_until("G28\n", "ok", Duration::from_secs(30)).await;
        if !out.lines().any(|l| l.starts_with("ok")) {
            fail!("G28 failed: {:?}", out);
        }
        send!("G90\n");
        send!("M206 X0 Y0\n");
        send!("G1 X50 Y50 F6000\n");
        send!("M400\n");
        let reference = simulation::head_position();

        // The offsets do not move the machine: the same physical point is now X70 Y70
        send!("M206 X20 Y-10\n");
        send!("G1 X70 Y40 F6000\n");
        send!("M400\n");
        if simulation::head_position() != reference {
            fail!("M206 moved the machine: {:?} vs {:?}", simulation::head_position(), reference);
        }
        // Where the end-stops are, in logical coordinates (head steps are counted from them)
        let (lx, ly) = match logical_xy(send!("M114\n").as_str()) {
            Some(xy) => xy,
            None => fail!("M114 without X/Y"),
        };
        let head = simulation::head_position();
        let (min_x, min_y) = (lx - head[0] as f64 / spm_x, ly - head[1] as f64 / spm_y);
        // Beyond the end-stops (5 mm), then beyond the end of the frame, and back
        for (x, y) in [(min_x - 5.0, min_y - 5.0), (min_x + size_x + 5.0, min_y + size_y + 5.0)] {
            send!(alloc::format!("G1 X{:.3} Y{:.3} F6000\n", x, y).as_str());
            send!("M400\n");
            let at = simulation::head_position();
            if at[0] < 0 || at[1] < 0 {
                fail!("beyond an end-stop: {:?}", at);
            }
            send!("G1 X70 Y40 F6000\n");
            send!("M400\n");
            if simulation::head_position() != reference {
                fail!(
                    "steps lost going to X{:.3} Y{:.3} (logical, M206 X20 Y-10): head {:?}, expected {:?}",
                    x, y, simulation::head_position(), reference
                );
            }
        }
        // M211 reports the soft end-stops (on by default) in logical coordinates, shifted by M206
        let out = send!("M211\n");
        let expected_min = alloc::format!("Min: X{:.2} Y{:.2}", min_x, min_y);
        if !out.contains("Soft endstops: On") || !out.contains(expected_min.as_str()) {
            fail!("M211 answered {:?} (expected {:?})", out, expected_min);
        }
        if !send!("M211 S0\n").contains("Soft endstops: Off") || !send!("M211 S1\n").contains("Soft endstops: On") {
            fail!("M211 S0/S1 did not switch the soft end-stops");
        }
        // Without the offsets, the same physical point is X50 Y50 again
        send!("M206 X0 Y0\n");
        send!("G1 X50 Y50 F6000\n");
        send!("M400\n");
        if simulation::head_position() != reference {
            fail!("drift after the offsets: {:?} vs {:?}", simulation::head_position(), reference);
        }
        end_test(test_name);
    }

    // T27: the heating waits released by the temperature control loop (M109/M190, also when
    // cooling), the hot-end auto fan and the report of a failed PID autotune
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-port-1",
        feature = "with-hot-end",
        feature = "with-motion",
        not(feature = "with-motion-anthropomorphic-kinematics")
    ))]
    {
        let test_name = "T27 [Heating waits, auto fan and autotune report]";
        begin_test(test_name);
        use embassy_time::{Duration, Instant, Timer};
        macro_rules! fail {
            ($what:expr, $out:expr) => {{
                hwa::error!("{}: {}: {:?}", test_name, $what, $out);
                finish_task(Err(test_name));
                return;
            }};
        }
        macro_rules! hot_end_temp {
            () => {
                processor.hot_end.lock().await.get_current_temp()
            };
        }
        let window = <hwa::Contract as hwa::HwiContract>::HOT_END_TEMP_WINDOW;
        #[cfg(feature = "with-ps-on")]
        let _ = serial_until("M80\n", "ok", Duration::from_secs(5)).await;

        // Start cold, so that M109 S has to wait for the heating
        let _ = serial_until("M104 S0\n", "ok", Duration::from_secs(5)).await;
        let t0 = Instant::now();
        while hot_end_temp!() > 60.0 {
            if t0.elapsed() > Duration::from_secs(90) {
                fail!("the hot-end does not cool down", Real::from_f32(hot_end_temp!()));
            }
            Timer::after(Duration::from_millis(250)).await;
        }
        #[cfg(feature = "with-fan-extra-1")]
        {
            // An unknown fan index is rejected
            expect_err("M106 P7 is an unknown fan index");
            let out = serial_until("M106 P7 S10\n", "ok", Duration::from_secs(5)).await;
            if !out.contains("unknown fan index") {
                fail!("M106 P7 was accepted", out);
            }
            // Manual setting of the extra fan, while cold
            let _ = serial_until("M106 P1 S127.5\n", "ok", Duration::from_secs(5)).await;
        }

        // M109 S answers only once the hot-end is at temperature. The heating from the ambient
        // temperature is already covered by T20: the simulated hot-end starts close to the target
        #[cfg(feature = "native")]
        printhor_hwi_native::simulation::set_heater_temperature(
            printhor_hwi_native::simulation::Heater::HotEnd,
            75.0,
        );
        let t0 = Instant::now();
        let out = serial_until("M109 S90\n", "ok", Duration::from_secs(60)).await;
        let temp = hot_end_temp!();
        if !out.contains("ok") || temp < 90.0 - window || t0.elapsed() < Duration::from_millis(500) {
            fail!("M109 S90 answered before reaching the target", (out, Real::from_f32(temp)));
        }

        // While hot, the hot-end fan runs the extra fan at full power, even against M106 P1: at
        // once (the floor of the manual setting), not only at the next control period
        #[cfg(feature = "with-fan-extra-1")]
        {
            Timer::after(Duration::from_millis(1200)).await;
            let _ = serial_until("M106 P1 S0\n", "ok", Duration::from_secs(5)).await;
            let _ = serial_until("M400\n", "ok", Duration::from_secs(5)).await;
            let power = processor.fan_extra1.lock().await.get_power();
            if (power - 100.0).abs() > 0.5 {
                fail!("M106 P1 S0 stops the hot-end fan while hot", Real::from_f32(power));
            }
            let _ = serial_until("M106 P1 S127.5\n", "ok", Duration::from_secs(5)).await;
            Timer::after(Duration::from_millis(1200)).await;
            let power = processor.fan_extra1.lock().await.get_power();
            if (power - 100.0).abs() > 0.5 {
                fail!("the hot-end fan does not run the extra fan while hot", Real::from_f32(power));
            }
        }

        // A PID autotune whose target is far below the current temperature fails at once: the
        // failure is reported and the heater is left off
        expect_err("an autotune whose target is below the current temperature fails");
        // Answered (once) after the failure report
        let out = serial_oks("M303 E0 S50 C3\n", 1, Duration::from_secs(5)).await;
        let failed = out.find("PID Autotune failed! Temperature too high");
        let answered = out.find("\nok");
        if !out.contains("PID Autotune start") || failed.is_none() || answered.is_none() || answered < failed {
            fail!("the failed autotune was not reported", out);
        }
        {
            let h = processor.hot_end.lock().await;
            if h.is_autotuning() || h.get_target_temp() != 0.0 {
                fail!("the failed autotune left the heater on", Real::from_f32(h.get_target_temp()));
            }
        }

        // M109 R also waits when cooling down to the target. The simulated hot-end cools slowly
        // (~40 s from 90ºC): it starts a few degrees above the window
        #[cfg(feature = "native")]
        printhor_hwi_native::simulation::set_heater_temperature(
            printhor_hwi_native::simulation::Heater::HotEnd,
            52.0,
        );
        let t0 = Instant::now();
        let out = serial_until("M109 R45\n", "ok", Duration::from_secs(90)).await;
        let temp = hot_end_temp!();
        if !out.contains("ok") || (temp - 45.0).abs() > window || t0.elapsed() < Duration::from_millis(500) {
            fail!("M109 R45 answered out of the window", (out, Real::from_f32(temp)));
        }
        // Cold, but with a target (M109 R45): the hot-end fan keeps running, as Klipper's heater_fan
        #[cfg(feature = "with-fan-extra-1")]
        {
            Timer::after(Duration::from_millis(1200)).await;
            let power = processor.fan_extra1.lock().await.get_power();
            if (power - 100.0).abs() > 0.5 {
                fail!("the hot-end fan stops with a target", Real::from_f32(power));
            }
        }
        let _ = serial_until("M104 S0\n", "ok", Duration::from_secs(5)).await;
        // Cold, with no target: the hot-end fan gives the extra fan back to its manual setting
        #[cfg(feature = "with-fan-extra-1")]
        {
            Timer::after(Duration::from_millis(1200)).await;
            let power = processor.fan_extra1.lock().await.get_power();
            if (power - 50.0).abs() > 1.5 {
                fail!("the manual extra fan setting was not restored", Real::from_f32(power));
            }
            // A target turns it on again, cold
            let _ = serial_until("M104 S40\n", "ok", Duration::from_secs(5)).await;
            Timer::after(Duration::from_millis(1200)).await;
            let power = processor.fan_extra1.lock().await.get_power();
            if (power - 100.0).abs() > 0.5 {
                fail!("a target does not turn the hot-end fan on", Real::from_f32(power));
            }
            let _ = serial_until("M104 S0\n", "ok", Duration::from_secs(5)).await;
            let _ = serial_until("M106 P1 S0\n", "ok", Duration::from_secs(5)).await;
            Timer::after(Duration::from_millis(1200)).await;
            let power = processor.fan_extra1.lock().await.get_power();
            if power > 0.5 {
                fail!("the extra fan is still on, cold and with no target", Real::from_f32(power));
            }
        }

        // The same for the hot-bed: M190 S waits for the heating, an autotune overshoot is reported
        #[cfg(feature = "with-hot-bed")]
        {
            let window = <hwa::Contract as hwa::HwiContract>::HOT_BED_TEMP_WINDOW;
            // As the hot-end: the heating from the ambient temperature is covered by T20
            #[cfg(feature = "native")]
            printhor_hwi_native::simulation::set_heater_temperature(
                printhor_hwi_native::simulation::Heater::HotBed,
                33.0,
            );
            let t0 = Instant::now();
            let out = serial_until("M190 S40\n", "ok", Duration::from_secs(60)).await;
            let temp = processor.hot_bed.lock().await.get_current_temp();
            if !out.contains("ok") || temp < 40.0 - window || t0.elapsed() < Duration::from_millis(500) {
                fail!("M190 S40 answered before reaching the target", (out, Real::from_f32(temp)));
            }
            expect_err("an autotune whose target is below the current temperature fails");
            let out = serial_oks("M303 E-1 S5 C3\n", 1, Duration::from_secs(5)).await;
            if !out.contains("PID Autotune failed! Temperature too high") {
                fail!("the failed hot-bed autotune was not reported", out);
            }
            let _ = serial_until("M140 S0\n", "ok", Duration::from_secs(5)).await;
        }

        end_test(test_name);
    }

    // Separator
    hwa::info!("##");

    // T28: print job control from a host: SD commands, the errors of M23/M24/M524 depending on
    // the job state, and the abort of a running job (M524)
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-port-1",
        feature = "with-print-job",
        feature = "with-motion",
        not(feature = "with-motion-anthropomorphic-kinematics")
    ))]
    {
        let test_name = "T28 [Print job control from the host]";
        begin_test(test_name);
        use embassy_time::Duration;
        let wait = Duration::from_secs(10);
        macro_rules! expect {
            ($line:expr, $needle:expr, $must:expr) => {{
                expect_err_if($line, &$must);
                let out = serial_until($line, $needle, wait).await;
                if !$must.iter().all(|m: &&str| out.contains(m)) {
                    hwa::error!("{}: {:?} answered: {:?}", test_name, $line, out);
                    finish_task(Err(test_name));
                    return;
                }
                out
            }};
        }
        #[cfg(feature = "with-ps-on")]
        let _ = serial_until("M80\n", "ok", wait).await;
        let _ = serial_until("G28\n", "ok", Duration::from_secs(30)).await;

        // The supported M codes are listed by a bare M
        expect!("M\n", "ok", ["echo: M105", "echo: M524", "ok"]);
        // M503 (sent by the TFTs at boot): every `echo:` line is a whole setting or comment. The
        // display pops up any other one (e.g. a bare `echo:  ` prefix) as an empty message
        for cmd in ["M503 S0\n", "M503 S1\n"] {
            let out = expect!(cmd, "ok", ["echo:  G21", "echo:  M92 ", "ok"]);
            let bad = out.lines().filter(|l| l.starts_with("echo:")).find(|l| {
                !(l.starts_with("echo:;") || l.starts_with("echo:  G") || l.starts_with("echo:  M"))
                    || l.trim_end().len() <= "echo:  M".len()
            });
            if bad.is_some() {
                hwa::error!("{}: {:?} answered an unexpected line {:?}: {:?}", test_name, cmd, bad, out);
                finish_task(Err(test_name));
                return;
            }
        }
        // The SD card is always mounted
        expect!("M21\n", "ok", ["ok"]);
        // M20 L: the files of every directory, each with its long path after its size (by the
        // short names when there is no long one)
        {
            let out = expect!("M20 L\n", "End file list", ["Begin file list", "End file list"]);
            let long = out.lines().find(|l| l.starts_with("TESTS/LONG.G "));
            if long.is_none_or(|l| l.split(' ').count() < 3) {
                hwa::error!("{}: M20 L did not list TESTS/LONG.G with its size and long path: {:?}", test_name, out);
                finish_task(Err(test_name));
                return;
            }
        }
        // M33: the long path of a file (Marlin's format, each entry by its short name when it has
        // no long one), or not found
        expect!("M33 TESTS/LONG.G\n", "ok", ["LONG.G", "ok"]);
        expect_err("M33 of a file that does not exist");
        expect!("M33 TESTS/NOPE.G\n", "ok", ["M33: TESTS/NOPE.G not found", "ok"]);
        // Outside a file being written (M28), M29 has nothing to end
        expect!("M29\n", "ok", ["ok"]);
        // The GRBL status query (`?`): answered without `ok`
        #[cfg(feature = "grbl-compat")]
        expect!("?\n", "<Idle", ["<Idle|MPos:"]);
        // Nothing to abort: no effect, answered ok (as Marlin)
        {
            let out = expect!("M524\n", "ok", ["No print job to abort", "ok"]);
            if out.contains(ERR) {
                hwa::error!("{}: a repeated order must answer ok: {:?}", test_name, out);
                finish_task(Err(test_name));
                return;
            }
        }

        // A running job...
        expect!("M23 TESTS/LONG.G\n", "ok", ["Now fresh file", "ok"]);
        expect!("M24\n", "Print job resumed", ["ok", "Print job resumed"]);
        // ...starting it again has no effect (ok, as Marlin), and it can not be replaced
        {
            let out = expect!("M24\n", "ok", ["already running", "ok"]);
            if out.contains(ERR) {
                hwa::error!("{}: a repeated order must answer ok: {:?}", test_name, out);
                finish_task(Err(test_name));
                return;
            }
        }
        expect!("M23 TESTS/NOHOME.G\n", "ok", ["Unable to set", ERR]);
        // ...nor is the card released (M22) or a file written to it (M28) while it runs
        expect_err("M22 and M28 are rejected while a job runs");
        expect!("M22\n", "ok", ["M22: SD card in use", "ok"]);
        expect!("M28 NEWJOB.G\n", "ok", ["M28: Not allowed while printing", "ok"]);
        // The job fills the queue (and waits there for room) while the host streams moves without
        // waiting for the `ok` (as Pronterface does with its interactive commands): both tasks wait
        // for a slot at once. The host moves are answered when queued, never rejected (BUSY)
        {
            use embassy_time::{Instant, Timer};
            use printhor_hwi_native::test_hooks;
            let t0 = Instant::now();
            while !event_bus.has_flags(EventFlags::MOV_QUEUE_FULL).await
                && t0.elapsed() < Duration::from_secs(10)
            {
                Timer::after(Duration::from_millis(5)).await;
            }
            if !event_bus.has_flags(EventFlags::MOV_QUEUE_FULL).await {
                hwa::error!("{}: the job did not fill the motion queue", test_name);
                finish_task(Err(test_name));
                return;
            }
            const N: usize = 5;
            test_hooks::serial_port_1_capture_start();
            test_hooks::serial_port_1_input(
                b"G0 X10 Y10\nG0 X20 Y10\nG0 X20 Y20\nG0 X10 Y20\nG0 X10 Y10\n",
            )
            .await;
            let t0 = Instant::now();
            while test_hooks::serial_port_1_captured().lines().filter(|l| l.starts_with("ok")).count() < N
                && t0.elapsed() < Duration::from_secs(30)
            {
                Timer::after(Duration::from_millis(5)).await;
            }
            Timer::after(RESPONSE_GRACE).await;
            let out = test_hooks::serial_port_1_capture_stop();
            let oks = out.lines().filter(|l| l.starts_with("ok")).count();
            if oks != N || out.contains("rror") {
                hwa::error!("{}: host moves during a job with a full queue answered {:?}", test_name, out);
                finish_task(Err(test_name));
                return;
            }
        }
        // M524 aborts it, and leaves the machine idle, with the heaters off
        expect_err("M524 aborts the running job: its motion is aborted");
        expect!("M524\n", "Print job aborted", ["Print job aborted"]);
        {
            let out = expect!("M524\n", "ok", ["No print job to abort", "ok"]);
            if out.contains(ERR) {
                hwa::error!("{}: a repeated order must answer ok: {:?}", test_name, out);
                finish_task(Err(test_name));
                return;
            }
        }

        // Nothing selected (the file was closed by M524): M24 and M25 are rejected
        expect!("M24\n", "ok", ["Unable to start/resume: NoFileSelected", ERR]);
        expect!("M25\n", "ok", ["Unable to pause", ERR]);

        // Pause/resume cycle: repeating an order has no effect (answered ok, as Marlin)
        {
            use embassy_time::Timer;
            expect!("M23 TESTS/LONG.G\n", "ok", ["Now fresh file", "ok"]);
            expect!("M24\n", "Print job resumed", ["Print job resumed"]);
            expect!("M25\n", "Print job paused", ["Print job paused"]);
            {
            let out = expect!("M25\n", "ok", ["already paused", "ok"]);
            if out.contains(ERR) {
                hwa::error!("{}: a repeated order must answer ok: {:?}", test_name, out);
                finish_task(Err(test_name));
                return;
            }
        }
            // Effective once the moves already planned are done
            let t0 = embassy_time::Instant::now();
            while !event_bus.has_flags(EventFlags::JOB_PAUSED).await
                && t0.elapsed() < Duration::from_secs(10)
            {
                Timer::after(Duration::from_millis(50)).await;
            }
            if !event_bus.has_flags(EventFlags::JOB_PAUSED).await
                || event_bus.has_flags(EventFlags::JOB_PRINTING).await
            {
                hwa::error!("{}: M25 did not pause the job", test_name);
                finish_task(Err(test_name));
                return;
            }
            expect!("M24\n", "Print job resumed", ["Print job resumed"]);
            {
            let out = expect!("M24\n", "ok", ["already running", "ok"]);
            if out.contains(ERR) {
                hwa::error!("{}: a repeated order must answer ok: {:?}", test_name, out);
                finish_task(Err(test_name));
                return;
            }
        }
            let t0 = embassy_time::Instant::now();
            while !event_bus.has_flags(EventFlags::JOB_PRINTING).await
                && t0.elapsed() < Duration::from_secs(10)
            {
                Timer::after(Duration::from_millis(50)).await;
            }
            if !event_bus.has_flags(EventFlags::JOB_PRINTING).await {
                hwa::error!("{}: M24 did not resume the job", test_name);
                finish_task(Err(test_name));
                return;
            }
        }

        // Runtime regression: M524 while printing, then M999. The job is closed (no fatal error,
        // no panic), the machine keeps answering, and M24 is rejected (no file selected)
        {
            use embassy_time::{Instant, Timer};
            use printhor_hwi_native::test_hooks;
            test_hooks::serial_port_1_capture_start();
            expect_err("M524 aborts the running job: its motion is aborted");
            expect!("M524\n", "Print job aborted", ["Print job aborted"]);
            expect!("M999\n", "ok", ["ok"]);
            let t0 = Instant::now();
            while !test_hooks::serial_port_1_captured().contains("Job aborted")
                && t0.elapsed() < Duration::from_secs(10)
            {
                Timer::after(Duration::from_millis(50)).await;
            }
            Timer::after(Duration::from_millis(500)).await;
            let out = test_hooks::serial_port_1_capture_stop();
            if out.contains("error at line") || out.contains("Done printing file") {
                hwa::error!("{}: M524 + M999 misbehaved: {:?}", test_name, out);
                finish_task(Err(test_name));
                return;
            }
            expect!("M105\n", "ok", ["ok"]);
            expect!("M24\n", "ok", ["NoFileSelected", ERR]);
            if event_bus.has_flags(EventFlags::JOB_PRINTING).await
                || event_bus.has_flags(EventFlags::JOB_PAUSED).await
            {
                hwa::error!("{}: job flags left set after M524", test_name);
                finish_task(Err(test_name));
                return;
            }
        }

        // M23 immediately followed by M24 (both in the same burst, as hosts stream them): the
        // events are queued, so the job starts with the selected file
        {
            use embassy_time::{Instant, Timer};
            use printhor_hwi_native::test_hooks;
            test_hooks::serial_port_1_capture_start();
            test_hooks::serial_port_1_input(b"M23 TESTS/LONG.G\nM24\n").await;
            let t0 = Instant::now();
            while !event_bus.has_flags(EventFlags::JOB_PRINTING).await
                && t0.elapsed() < Duration::from_secs(10)
            {
                Timer::after(Duration::from_millis(50)).await;
            }
            Timer::after(Duration::from_millis(500)).await;
            let out = test_hooks::serial_port_1_capture_stop();
            if !event_bus.has_flags(EventFlags::JOB_PRINTING).await
                || out.contains("error at line")
                || out.contains("No file selected")
            {
                hwa::error!("{}: M23+M24 burst did not start the job: {:?}", test_name, out);
                finish_task(Err(test_name));
                return;
            }

            // Progress while printing: M27 reports the bytes of the file, M73 the slicer values
            // (or the percentage of the file when the slicer gave none)
            let out = expect!("M27\n", "ok", ["SD printing byte ", "ok"]);
            let progress_ok = out
                .lines()
                .find_map(|l| l.strip_prefix("SD printing byte "))
                .and_then(|rest| rest.split_once('/'))
                .and_then(|(pos, size)| Some((pos.trim().parse::<u32>().ok()?, size.trim().parse::<u32>().ok()?)))
                .map_or(false, |(pos, size)| size > 0 && pos > 0 && pos <= size);
            if !progress_ok {
                hwa::error!("{}: bad M27 report: {:?}", test_name, out);
                finish_task(Err(test_name));
                return;
            }
            expect!("M73\n", "ok", ["echo: Progress: ", "%", "ok"]);
            expect!("M73 P25 R30\n", "ok", ["ok"]);
            expect!("M73\n", "ok", ["Progress: 25%; Remaining: 30 min"]);

            // M27 S1: periodic reports to this channel, until M27 S0
            expect!("M27 S1\n", "ok", ["ok"]);
            // (every second: at least one report in two seconds, none in more than one after S0)
            test_hooks::serial_port_1_capture_start();
            Timer::after(Duration::from_millis(2000)).await;
            let reports = test_hooks::serial_port_1_capture_stop().matches("SD printing byte").count();
            expect!("M27 S0\n", "ok", ["ok"]);
            test_hooks::serial_port_1_capture_start();
            Timer::after(Duration::from_millis(1300)).await;
            let after_off = test_hooks::serial_port_1_capture_stop().matches("SD printing byte").count();
            if reports == 0 || after_off != 0 {
                hwa::error!("{}: M27 S auto-report: {} reports (S1), {} after S0", test_name, reports, after_off);
                finish_task(Err(test_name));
                return;
            }

            expect_err("M524 aborts the running job: its motion is aborted");
            expect!("M524\n", "Print job aborted", ["Print job aborted"]);
            // Nothing printed any more, right after M524
            expect!("M27\n", "ok", ["Not SD printing"]);
            expect!("M73\n", "ok", ["Progress: -"]);
        }
        #[cfg(feature = "with-hot-end")]
        if processor.hot_end.lock().await.get_target_temp() != 0.0 {
            hwa::error!("{}: M524 left the hot-end on", test_name);
            finish_task(Err(test_name));
            return;
        }

        // An emergency stop while the job waits for the heating (M109 in the file) aborts the job
        #[cfg(feature = "with-hot-end")]
        {
            use embassy_time::{Instant, Timer};
            use printhor_hwi_native::test_hooks;
            expect!("M23 TESTS/WAITTEMP.G\n", "ok", ["Now fresh file"]);
            expect!("M24\n", "Print job resumed", ["Print job resumed"]);
            Timer::after(Duration::from_secs(1)).await;
            if !event_bus.has_flags(EventFlags::JOB_PRINTING).await {
                hwa::error!("{}: WAITTEMP.G is not waiting for the heating", test_name);
                finish_task(Err(test_name));
                return;
            }
            // Captured from M112 to M999: the job may report its abort after any of both
            test_hooks::serial_port_1_capture_start();
            expect_err("M112 while the job waits for the heating: the machine halts and the job is aborted");
            test_hooks::serial_port_1_input(b"M112\n").await;
            let t0 = Instant::now();
            while !test_hooks::serial_port_1_captured().contains("Printer halted")
                && t0.elapsed() < Duration::from_secs(10)
            {
                Timer::after(Duration::from_millis(50)).await;
            }
            test_hooks::serial_port_1_input(b"M999\n").await;
            while !test_hooks::serial_port_1_captured().contains("Job aborted")
                && t0.elapsed() < Duration::from_secs(20)
            {
                Timer::after(Duration::from_millis(50)).await;
            }
            Timer::after(Duration::from_millis(300)).await;
            let out = test_hooks::serial_port_1_capture_stop();
            if !out.contains("Printer halted")
                || !out.contains("Job aborted")
                || out.contains("Done printing file")
                || event_bus.has_flags(EventFlags::JOB_PRINTING).await
            {
                hwa::error!("{}: WAITTEMP.G was not aborted by M112: {:?}", test_name, out);
                finish_task(Err(test_name));
                return;
            }
        }

        // M524 while the job waits for the heating (M109 in the file): the wait is interrupted,
        // the job is aborted right away, no M112 needed
        #[cfg(feature = "with-hot-end")]
        {
            use embassy_time::{Instant, Timer};
            expect!("M23 TESTS/WAITTEMP.G\n", "ok", ["Now fresh file"]);
            expect!("M24\n", "Print job resumed", ["Print job resumed"]);
            Timer::after(Duration::from_secs(1)).await;
            expect_err("M524 interrupts the heating wait of the job and aborts it");
            expect!("M524\n", "Print job aborted", ["Print job aborted"]);
            let t0 = Instant::now();
            while (event_bus.has_flags(EventFlags::JOB_PRINTING).await
                || event_bus.has_flags(EventFlags::JOB_PAUSED).await)
                && t0.elapsed() < Duration::from_secs(3)
            {
                Timer::after(Duration::from_millis(50)).await;
            }
            if event_bus.has_flags(EventFlags::JOB_PRINTING).await {
                hwa::error!("{}: M524 did not interrupt the heating wait", test_name);
                finish_task(Err(test_name));
                return;
            }
        }

        end_test(test_name);
    }

    // G30: single probe. The probe is the Z end-stop of the simulator
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-port-1",
        feature = "with-motion",
        not(feature = "with-motion-anthropomorphic-kinematics"),
        feature = "with-probe",
        feature = "with-z-axis",
        feature = "with-x-axis",
        feature = "with-y-axis"
    ))]
    {
        let test_name = "T30 [G30 single probe]";
        begin_test(test_name);
        use embassy_time::Duration;
        let wait = Duration::from_secs(30);
        macro_rules! expect {
            ($line:expr, $needle:expr, $must:expr) => {{
                expect_err_if($line, &$must);
                let out = serial_until($line, $needle, wait).await;
                if !$must.iter().all(|m: &&str| out.contains(m)) {
                    hwa::error!("{}: {:?} answered: {:?}", test_name, $line, out);
                    finish_task(Err(test_name));
                    return;
                }
                out
            }};
        }
        #[cfg(feature = "with-ps-on")]
        let _ = serial_until("M80\n", "ok", wait).await;
        let _ = serial_until("M206 Z0\n", "ok", wait).await;
        // After G28 the head is parked at the minimum of the X/Y travel (Z sampled at the safe
        // homing point, as Marlin's Z_SAFE_HOMING): G30 at the current XY probes there
        let homed = {
            let cfg = processor.motion_planner.motion_config();
            let (p, o) = (cfg.get_logical_travel().0, cfg.get_probe_offset());
            let at = |c: hwa::CoordSel| {
                (p.get_coord(c).unwrap_or(math::ZERO) + o.get_coord(c).unwrap_or(math::ZERO)).to_f64()
            };
            alloc::format!("Bed X: {:.2} Y: {:.2} Z: ", at(hwa::CoordSel::X), at(hwa::CoordSel::Y))
        };
        // Sent right after G28: G30 waits for the homing
        let _ = hwa::controllers::take_deployed_while_moving();
        printhor_hwi_native::test_hooks::serial_port_1_input(b"G28\n").await;
        let out = expect!("G30\n", "Bed X", [homed.as_str()]);
        // Z0 is the bed (the plane where the probe triggers at homing), as in Marlin: a flat bed
        // probes at Z 0
        let z = out
            .lines()
            .find_map(|l| l.split("Z: ").nth(1))
            .and_then(|v| v.trim().parse::<f32>().ok());
        if !z.map_or(false, |z| z.abs() < 0.05) {
            hwa::error!("{}: unexpected probed Z: {:?}", test_name, out);
            finish_task(Err(test_name));
            return;
        }
        // As after the homing: X and Y do not change, Z is left the clearance above where the
        // probe triggered (the bed, Z0)
        let xy = |s: &str| {
            s.lines()
                .find(|l| l.starts_with("X:"))
                .map(|l| alloc::string::String::from(l.split(" Z:").next().unwrap_or("")))
        };
        let z_of = |s: &str| {
            s.lines()
                .find(|l| l.starts_with("X:"))
                .and_then(|l| l.split("Z:").nth(1))
                .and_then(|v| v.split_whitespace().next())
                .and_then(|v| v.parse::<f32>().ok())
        };
        let clearance = hwa::drivers::motion_driver::homing_z_clearance().to_f64() as f32;
        let before = expect!("M114\n", "ok", ["X:"]);
        expect!("G30\n", "ok", ["Bed X: "]);
        let after = expect!("M114\n", "ok", ["X:"]);
        if xy(&before) != xy(&after) || !z_of(&after).is_some_and(|z| (z - clearance).abs() < 0.05) {
            hwa::error!("{}: G30 left the position at {:?} (from {:?})", test_name, after, before);
            finish_task(Err(test_name));
            return;
        }
        // From low (as after printing a first layer): Z is raised before deploying the probe, and
        // the bed is still found at Z0
        expect!("G1 Z0.3 F600\n", "ok", ["ok"]);
        let out = expect!("G30\n", "Bed X", ["Bed X: "]);
        let z = out
            .lines()
            .find_map(|l| l.split("Z: ").nth(1))
            .and_then(|v| v.trim().parse::<f32>().ok());
        let after = expect!("M114\n", "ok", ["X:"]);
        if !z.is_some_and(|z| z.abs() < 0.05) || !z_of(&after).is_some_and(|z| (z - clearance).abs() < 0.05) {
            hwa::error!("{}: G30 from Z0.3: {:?} then {:?}", test_name, out, after);
            finish_task(Err(test_name));
            return;
        }
        // The probe is deployed once the head stands still (after the raise), never while moving
        if hwa::controllers::take_deployed_while_moving() {
            hwa::error!("{}: the probe was deployed while moving", test_name);
            finish_task(Err(test_name));
            return;
        }
        // A G30 after another one: the nozzle is already the clearance above the bed, no raise
        // (Marlin's do_z_clearance: up to it, never up from it). The descent starts at once
        {
            use printhor_hwi_native::{simulation, test_hooks};
            let z0 = simulation::head_position()[2];
            let deadline = embassy_time::Instant::now() + wait;
            test_hooks::serial_port_1_capture_start();
            test_hooks::serial_port_1_input(b"G30\n").await;
            let mut top = z0;
            while embassy_time::Instant::now() < deadline
                && !test_hooks::serial_port_1_captured().lines().any(|l| l.starts_with("ok"))
            {
                top = top.max(simulation::head_position()[2]);
                embassy_time::Timer::after(Duration::from_millis(1)).await;
            }
            let out = test_hooks::serial_port_1_capture_stop();
            if !out.contains("Bed X: ") || top > z0 + 2 {
                hwa::error!("{}: a G30 after another one raised Z first: {} -> {} steps: {:?}", test_name, z0, top, out);
                finish_task(Err(test_name));
                return;
            }
        }
        // The raise before deploying the probe goes at the speed the homing raises Z (Marlin's
        // Z_PROBE_FEEDRATE_FAST), not at the max Z speed: a fast raise may lose steps, which
        // corrupts the probed height. Timed on the Z steps: from the first one up to the clearance
        // above the bed plane, from Z2 (2 mm above the bed: it is at Z0 here)
        expect!("G1 Z2 F600\n", "ok", ["ok"]);
        expect!("M400\n", "ok", ["ok"]);
        {
            use embassy_time::{Instant, Timer};
            use hwa::controllers::step_trace;
            use printhor_hwi_native::test_hooks;
            let cfg = processor.motion_planner.motion_config();
            let spm = cfg.get_steps_per_space_unit_as_vector();
            let spm_z = spm.z.map_or(0.0, |v| v.to_f64());
            let speed = hwa::drivers::motion_driver::z_probe_speed(&spm).to_f64();
            let raise = cfg.get_logical_trigger_z().to_f64() + hwa::drivers::motion_driver::probe_deploy_clearance().to_f64() - 2.0;
            let raise_steps = (raise * spm_z).round() as i64;
            let z0 = step_trace::current()[2];
            test_hooks::serial_port_1_capture_start();
            test_hooks::serial_port_1_input(b"G30\n").await;
            let deadline = Instant::now() + wait;
            let (mut started, mut took) = (None, None);
            while Instant::now() < deadline && took.is_none() {
                let dz = step_trace::current()[2] - z0;
                let now = Instant::now();
                if started.is_none() && dz > 0 {
                    started = Some(now);
                }
                if dz >= raise_steps {
                    took = started.map(|t0: Instant| (now - t0).as_micros() as f64 / 1e6);
                }
                Timer::after(Duration::from_millis(2)).await;
            }
            while Instant::now() < deadline && !test_hooks::serial_port_1_captured().lines().any(|l| l.starts_with("ok")) {
                Timer::after(Duration::from_millis(5)).await;
            }
            let out = test_hooks::serial_port_1_capture_stop();
            // At the probing speed (the S-curve ramps add time): 80% of raise / speed at least
            let at_least = 0.8 * raise / speed;
            hwa::info!("{}: deploy raise of {} mm in {:?} s (probing speed {} mm/s)", test_name, raise, took, speed);
            if !out.contains("Bed X: ") || !took.is_some_and(|t| t >= at_least) {
                hwa::error!("{}: G30 raised {} mm in {:?} s (at least {} s at {} mm/s): {:?}", test_name, raise, took, at_least, speed, out);
                finish_task(Err(test_name));
                return;
            }
        }
        let pos = |s: &str| s.lines().find(|l| l.starts_with("X:")).map(alloc::string::String::from);
        // At X Y (absolute, also in relative mode)
        expect!("G30 X10 Y20\n", "ok", ["Bed X: 10.00 Y: 20.00 Z: "]);
        expect!("G91\n", "ok", ["ok"]);
        expect!("G30 X30 Y40\n", "ok", ["Bed X: 30.00 Y: 40.00 Z: "]);
        // Beyond the end-stops (soft end-stops): not probed, as Marlin
        let before = expect!("M114\n", "ok", ["X:"]);
        expect_err("G30 beyond the end-stops is not probed");
        let out = serial_until("G30 X-10 Y-20\n", "ok", embassy_time::Duration::from_secs(10)).await;
        if !out.contains("?Position out of reach") || out.contains("Bed X") {
            hwa::error!("{}: G30 beyond the end-stops answered {:?}", test_name, out);
            finish_task(Err(test_name));
            return;
        }
        let after = expect!("M114\n", "ok", ["X:"]);
        if pos(&before) != pos(&after) {
            hwa::error!("{}: an unreachable G30 moved: {:?} -> {:?}", test_name, before, after);
            finish_task(Err(test_name));
            return;
        }
        expect!("G90\n", "ok", ["ok"]);

        // Not triggered within the allowed descent (G92 Z-20: the machine believes the nozzle is
        // 20 mm lower than it is, so only the overtravel is allowed above the real bed): a
        // safeguard, the machine goes to alarm mode
        expect_err("G30 that does not trigger within the allowed descent: probing failed, the machine halts");
        expect!("G92 Z-20\n", "ok", ["ok"]);
        expect!("G30\n", "Probing failed", ["Error:Probing failed"]);
        if !event_bus.has_flags(EventFlags::SYS_ALARM).await {
            hwa::error!("{}: no alarm after a failed probe", test_name);
            finish_task(Err(test_name));
            return;
        }
        // Recoverable
        expect!("M999\n", "ok", ["ok"]);
        expect!("M206 Z0\n", "ok", ["ok"]);
        #[cfg(feature = "with-ps-on")]
        let _ = serial_until("M80\n", "ok", wait).await;
        expect!("G28\n", "ok", ["ok"]);
        expect!("G30\n", "ok", [homed.as_str()]);

        // M851: the probe offset is configurable and used by the positioning: the probe (not the
        // nozzle) goes to the requested point, and the homing samples Z with the probe over the
        // bed center (then parks the nozzle)
        expect!("M851 X-10 Y5 Z-1.5\n", "ok", ["ok"]);
        expect!("M851\n", "ok", ["Probe Offset X-10.00 Y5.00 Z-1.50"]);
        expect!("G30 X50 Y60\n", "ok", ["Bed X: 50.00 Y: 60.00 Z: "]);
        expect!("G28\n", "ok", ["ok"]);
        let homed = {
            let cfg = processor.motion_planner.motion_config();
            let (p, o) = (cfg.get_logical_travel().0, cfg.get_probe_offset());
            let at = |c: hwa::CoordSel| {
                (p.get_coord(c).unwrap_or(math::ZERO) + o.get_coord(c).unwrap_or(math::ZERO)).to_f64()
            };
            alloc::format!("Bed X: {:.2} Y: {:.2} Z: ", at(hwa::CoordSel::X), at(hwa::CoordSel::Y))
        };
        let out = expect!("G30\n", "Bed X", [homed.as_str()]);
        // The bed is still Z0 (the homing accounted the probe Z offset)
        let z = out
            .lines()
            .find_map(|l| l.split("Z: ").nth(1))
            .and_then(|v| v.trim().parse::<f32>().ok());
        if !z.map_or(false, |z| z.abs() < 0.05) {
            hwa::error!("{}: unexpected probed Z with a probe offset: {:?}", test_name, out);
            finish_task(Err(test_name));
            return;
        }
        // The probed Z is the height above the bed plane of the homing, whatever its logical Z: with
        // a home offset (M206, as a homing point above Z0 would, Marlin's Z_MIN_POS) a flat bed still
        // probes at Z 0 (not at the offset)
        expect!("M206 Z5\n", "ok", ["ok"]);
        let out = expect!("G30\n", "Bed X", ["Bed X: "]);
        let z = out
            .lines()
            .find_map(|l| l.split("Z: ").nth(1))
            .and_then(|v| v.trim().parse::<f32>().ok());
        if !z.map_or(false, |z| z.abs() < 0.05) {
            hwa::error!("{}: unexpected probed Z with a home offset (M206 Z5): {:?}", test_name, out);
            finish_task(Err(test_name));
            return;
        }
        expect!("M206 Z0\n", "ok", ["ok"]);
        expect!("M851 X0 Y0 Z0\n", "ok", ["ok"]);

        end_test(test_name);
    }

    // T31: motion execution metrics (M800). Only one test configuration is built with the
    // `motion-metrics` feature (see the coverage of CI): there the report must account the moves
    // just executed; elsewhere M800 must just say that the feature is not built
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-port-1",
        feature = "with-motion",
        feature = "with-x-axis",
        not(feature = "with-motion-anthropomorphic-kinematics")
    ))]
    {
        let test_name = "T31 [Motion metrics (M800)]";
        begin_test(test_name);
        use embassy_time::Duration;
        let wait = Duration::from_secs(10);
        macro_rules! expect {
            ($line:expr, $must:expr) => {{
                let out = serial_until($line, "ok", wait).await;
                if !$must.iter().all(|m: &&str| out.contains(m)) {
                    hwa::error!("{}: {:?} answered: {:?}", test_name, $line, out);
                    finish_task(Err(test_name));
                    return;
                }
                out
            }};
        }
        #[cfg(feature = "with-ps-on")]
        expect!("M80\n", ["ok"]);
        expect!("G28\n", ["ok"]);
        expect!("M800 S0\n", ["ok"]);
        expect!("G90\n", ["ok"]);
        expect!("G1 X10 F3000\n", ["ok"]);
        expect!("G1 X20 F3000\n", ["ok"]);
        expect!("M400\n", ["ok"]);
        #[cfg(feature = "motion-metrics")]
        {
            let out = expect!(
                "M800\n",
                [
                    "echo:M800 timing clock=",
                    "echo:M800 window=",
                    "echo:M800 isr ticks=",
                    "echo:M800 tick clock=",
                    "echo:M800 tick_cycles idle=",
                    "echo:M800 tick_max idle=",
                    "echo:M800 tick_count idle=",
                    "echo:M800 planner n=",
                    "ok"
                ]
            );
            // The kinds of tick: the moves stepped one motor (X) on some ticks
            let stepping_ticks = out
                .lines()
                .find_map(|l| l.strip_prefix("echo:M800 tick_count "))
                .and_then(|rest| rest.split_whitespace().find_map(|w| w.strip_prefix("s1=")))
                .and_then(|n| n.parse::<u32>().ok());
            if !stepping_ticks.is_some_and(|n| n > 0) {
                hwa::error!("{}: no tick stepping one motor: {:?}", test_name, out);
                finish_task(Err(test_name));
                return;
            }
            // The two moves since the reset are accounted
            let segments = out
                .lines()
                .find_map(|l| l.strip_prefix("echo:M800 segments n="))
                .and_then(|rest| rest.split_whitespace().next())
                .and_then(|n| n.parse::<u32>().ok());
            if !segments.is_some_and(|n| n >= 2) {
                hwa::error!("{}: the moves were not accounted: {:?}", test_name, out);
                finish_task(Err(test_name));
                return;
            }
        }
        #[cfg(not(feature = "motion-metrics"))]
        expect!("M800\n", ["build with the motion-metrics feature", "ok"]);
        end_test(test_name);
    }

    // Separator
    hwa::info!("##");

    // T32: the homing (and probing) moves are executed by the step ISR, which checks the end-stops
    // on every tick: no step is commanded once an end-stop is active. The simulator loses the
    // steps that would take the head beyond an end-stop, while the step trace counts every
    // commanded step: both keep the same offset when no step is commanded past the end-stops.
    // The offsets are of the motors (the head axes on cartesian machines, A and B on Core-XY)
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-port-1",
        feature = "with-motion",
        feature = "with-x-axis",
        feature = "with-y-axis",
        feature = "with-z-axis",
        not(feature = "with-motion-delta-kinematics"),
        not(feature = "with-motion-anthropomorphic-kinematics")
    ))]
    {
        let test_name = "T32 [Homing in the step ISR: no step past the end-stops]";
        begin_test(test_name);
        use embassy_time::Duration;
        use hwa::controllers::step_trace;
        use printhor_hwi_native::simulation;
        macro_rules! fail {
            ($what:expr, $out:expr) => {{
                hwa::error!("{}: {}: {:?}", test_name, $what, $out);
                finish_task(Err(test_name));
                return;
            }};
        }
        #[cfg(feature = "with-ps-on")]
        let _ = serial_until("M80\n", "ok", Duration::from_secs(5)).await;
        // From away of the end-stops
        let _ = serial_until("G28\n", "ok", Duration::from_secs(30)).await;
        let _ = serial_oks("G91\nG1 X20 Y20 Z5 F3000\nG90\nM400\n", 4, Duration::from_secs(10)).await;
        let offset_before: [i64; 3] = {
            let (motors, trace) = (simulation::motor_position(), step_trace::current());
            core::array::from_fn(|i| motors[i] - trace[i])
        };
        let out = serial_until("G28\n", "ok", Duration::from_secs(30)).await;
        if !out.lines().any(|l| l.starts_with("ok")) {
            fail!("G28 failed", out);
        }
        // G28 answers before its park ends (from the Z probe point to the start of the travel):
        // the steps are counted, and the next scenario resets the simulator, once it ended
        let out = serial_until("M400\n", "ok", Duration::from_secs(30)).await;
        if !out.lines().any(|l| l.starts_with("ok")) {
            fail!("M400 failed", out);
        }
        let motors = simulation::motor_position();
        let trace = step_trace::current();
        let lost: [i64; 3] = core::array::from_fn(|i| offset_before[i] - (motors[i] - trace[i]));
        if lost != [0, 0, 0] {
            fail!("steps commanded past the end-stops (motors X/A, Y/B, Z)", lost);
        }
        end_test(test_name);
    }

    // Separator
    hwa::info!("##");

    // T32b: the homing of a Core-XY machine. The end-stops are head axes (X and Y of the head,
    // whatever motors move it) and the homing directions are translated to the motors (X: A and B
    // the same way, Y: opposite). From the corner of both end-stops, and with an axis homed alone
    // while the other one is at its end-stop (the motor stepped first used to lose its step in
    // the simulator), no step is commanded past the end-stops, and the position the firmware
    // reports (M114) is where the head is
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-port-1",
        feature = "with-motion",
        feature = "with-motion-core-xy-kinematics",
        feature = "with-x-axis",
        feature = "with-y-axis",
        feature = "with-z-axis"
    ))]
    {
        let test_name = "T32b [Core-XY homing: head end-stops, motor directions and position]";
        begin_test(test_name);
        use embassy_time::Duration;
        use hwa::controllers::step_trace;
        use printhor_hwi_native::simulation;
        macro_rules! fail {
            ($($arg:tt)*) => {{
                hwa::error!("{}: {}", test_name, alloc::format!($($arg)*).as_str());
                simulation::configure_head(simulation::DEFAULT_HEAD_POSITION_STEPS);
                finish_task(Err(test_name));
                return;
            }};
        }
        macro_rules! send {
            ($line:expr) => {{
                let out = serial_exchange_timeout($line, Duration::from_secs(60)).await;
                if !out.lines().any(|l| l.starts_with("ok")) {
                    fail!("{:?} answered {:?}", $line, out);
                }
                out
            }};
        }
        // The logical X, Y of M114
        fn logical_xy(out: &str) -> Option<(f64, f64)> {
            let value = |axis: &str| {
                out.split_whitespace()
                    .find_map(|w| w.strip_prefix(axis))
                    .and_then(|v| v.parse::<f64>().ok())
            };
            Some((value("X:")?, value("Y:")?))
        }
        // Motor position minus commanded steps: it changes when the simulator loses a step
        fn motor_offset() -> [i64; 3] {
            let (motors, trace) = (simulation::motor_position(), step_trace::current());
            core::array::from_fn(|i| motors[i] - trace[i])
        }
        let config = processor.motion_planner.motion_config();
        let spm = config.get_steps_per_space_unit_as_vector();
        let spm_xy = [spm.x.map(|v| v.to_f64()).unwrap_or(1.0), spm.y.map(|v| v.to_f64()).unwrap_or(1.0)];
        let home = hwa::Contract::DEFAULT_WORLD_ORIGIN_WU;
        let home_xy = [home.x.map(|v| v.to_f64()).unwrap_or(0.0), home.y.map(|v| v.to_f64()).unwrap_or(0.0)];

        #[cfg(feature = "with-ps-on")]
        send!("M80\n");
        send!("M206 X0 Y0\n");
        // The firmware reports (M114) where the head is (the head steps count from the minimum of
        // the travel, the homing point): within a step, once the motion ended (the park after a
        // homing is a planned move behind it)
        macro_rules! check_position {
            ($what:expr) => {{
                send!("M400\n");
                let (lx, ly) = match logical_xy(send!("M114\n").as_str()) {
                    Some(xy) => xy,
                    None => fail!("{}: M114 without X/Y", $what),
                };
                let head = simulation::head_position();
                for (i, l) in [lx, ly].iter().enumerate() {
                    let expected = ((l - home_xy[i]) * spm_xy[i]).round() as i64;
                    if (expected - head[i]).abs() > 1 {
                        fail!(
                            "{}: M114 X{:.3} Y{:.3} but the head is at {:?} steps (axis {} expected at {})",
                            $what, lx, ly, head, i, expected
                        );
                    }
                }
            }};
        }

        // 1. From the corner of both end-stops
        simulation::configure_head([0, 0, simulation::DEFAULT_HEAD_POSITION_STEPS[2]]);
        let before = motor_offset();
        let out = serial_until("G28\n", "ok", Duration::from_secs(30)).await;
        if !out.lines().any(|l| l.starts_with("ok")) {
            fail!("G28 from the corner failed: {:?}", out);
        }
        // G28 answers before its park ends (from the Z probe point, the center of the travel by
        // default, to the start of the travel): the steps are counted once the motion ended
        send!("M400\n");
        // Against the end-stops at the beginning, nothing is commanded beyond them
        let lost: [i64; 3] = core::array::from_fn(|i| before[i] - motor_offset()[i]);
        if lost != [0, 0, 0] {
            fail!("G28 from the corner: steps commanded past the end-stops (A, B, Z): {:?}", lost);
        }
        check_position!("G28 from the corner");

        // 2. Each axis homed alone, the other one away and then at the minimum of its travel. The
        // position is known: the axis homed parks at the minimum of its travel afterwards (a planned
        // move behind the homing, M400 waits for it), where its end-stop is unless it is homed
        // towards its maximum
        let to_max = hwa::controllers::HomingPlan::homed_to_max();
        let at_min = |i: usize, axis: simulation::Axis, coord: hwa::CoordSel| {
            simulation::head_position()[i].abs() <= 1 && simulation::end_stop_active(axis) != to_max.contains(coord)
        };
        let (at_min_x, at_min_y) = (
            || at_min(0, simulation::Axis::X, hwa::CoordSel::X),
            || at_min(1, simulation::Axis::Y, hwa::CoordSel::Y),
        );
        send!("G90\n");
        send!("G1 X30 Y40 F6000\n");
        send!("M400\n");
        let before = motor_offset();
        let at_xy = simulation::head_position();
        send!("G28 X\n");
        send!("M400\n");
        let head = simulation::head_position();
        if !at_min_x() || head[1] != at_xy[1] {
            fail!("G28 X: the head is at {:?} (from {:?}): X at the minimum of its travel and Y unchanged expected", head, at_xy);
        }
        send!("G28 Y\n");
        send!("M400\n");
        let head = simulation::head_position();
        if !at_min_x() || !at_min_y() {
            fail!("G28 Y (X at the minimum): the head is at {:?}: both at the minimum of their travel expected", head);
        }
        // Y again, now with X at the minimum: the head goes back and forth along Y only
        send!("G28 Y\n");
        send!("M400\n");
        if simulation::head_position()[..2] != head[..2] {
            fail!("G28 Y repeated: the head moved from {:?} to {:?}", head, simulation::head_position());
        }
        let lost: [i64; 3] = core::array::from_fn(|i| before[i] - motor_offset()[i]);
        if lost != [0, 0, 0] {
            fail!("G28 X / G28 Y: steps commanded past the end-stops (A, B, Z): {:?}", lost);
        }
        check_position!("G28 X, G28 Y");
        // Z, at the safe homing point: the position is known again, moves are allowed
        send!("G28 Z\n");
        check_position!("G28 Z");
        send!("G1 X50 Y50 F6000\n");
        send!("M400\n");
        check_position!("G1 X50 Y50 after the partial homing");

        // Back to the default initial position, homed
        simulation::configure_head(simulation::DEFAULT_HEAD_POSITION_STEPS);
        let out = serial_until("G28\n", "ok", Duration::from_secs(30)).await;
        if !out.lines().any(|l| l.starts_with("ok")) {
            fail!("final G28 failed: {:?}", out);
        }
        // Its park ended before the next scenario resets the simulator
        send!("M400\n");
        end_test(test_name);
    }

    // Separator
    hwa::info!("##");

    // T33: the tool actions (M106/M107, M3-M5, M7-M9) are queued with the motion: each one takes
    // effect exactly where the motion queued before it ends (the step position of the junction),
    // without breaking the motion chaining (the junction keeps its speed). Alone, they apply
    // right away (also with the steppers parked); never the laser in dry run; M410 turns it off
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-port-1",
        feature = "with-motion",
        feature = "with-motion-chaining",
        feature = "with-x-axis",
        feature = "with-y-axis",
        feature = "with-z-axis",
        feature = "with-laser-or-spindle",
        feature = "with-fan-extra-1",
        not(feature = "with-motion-core-xy-kinematics"),
        not(feature = "with-motion-delta-kinematics"),
        not(feature = "with-motion-anthropomorphic-kinematics")
    ))]
    {
        let test_name = "T33 [Tool actions queued with the motion]";
        begin_test(test_name);
        use crate::tasks::task_stepper::segment_trace;
        use embassy_time::{Duration, Instant, Timer};
        use hwa::controllers::motion_control::STEP_DRIVER;
        use hwa::controllers::{CutterState, ToolActions, step_trace, tool_trace};
        macro_rules! fail {
            ($what:expr, $out:expr) => {{
                hwa::error!("{}: {}: {:?}", test_name, $what, $out);
                finish_task(Err(test_name));
                return;
            }};
        }
        macro_rules! exchange {
            ($line:expr) => {{
                let out = serial_until($line, "ok", Duration::from_secs(20)).await;
                if !out.lines().any(|l| l.starts_with("ok")) {
                    fail!(alloc::format!("{:?} failed", $line), out);
                }
                out
            }};
        }
        macro_rules! laser_power {
            () => {
                processor._laser.lock().await.get_power()
            };
        }
        #[cfg(feature = "with-ps-on")]
        exchange!("M80\n");
        exchange!("G28\n");
        exchange!("G90\n");
        exchange!("G1 X10 Y10 F3000\n");
        exchange!("M400\n");
        // The tool actions are synchronized with the commanded motion: with input shaping the
        // shaped axes lag it (the time centroid of the shaper), so their positions are checked
        // without it. Applied from the next stop: at rest here
        #[cfg(feature = "with-input-shaping")]
        let shaping = processor.motion_planner.motion_config().get_input_shaping();
        #[cfg(feature = "with-input-shaping")]
        exchange!("M593 F0\n");
        let spm_x = processor
            .motion_planner
            .motion_config()
            .get_steps_per_space_unit_as_vector()
            .get_coord(hwa::CoordSel::X)
            .map(|v| v.to_f64())
            .unwrap_or(0.0);
        let origin = step_trace::current();
        let steps_at = |x: f64| origin[0] + ((x - 10.0) * spm_x).round() as i64;

        // A run of collinear moves with tool actions between them. The first move is executed at
        // once (alone): the tool actions are placed at the junctions of the next ones
        tool_trace::start();
        segment_trace::start();
        let out = serial_oks(
            "G1 X12 F3000\nG1 X15\nM3 S255\nG1 X20\nM5\nM106 P1 S255\nG1 X25\nM106 P1 S0\nG1 X30\nM400\n",
            10,
            Duration::from_secs(30),
        )
        .await;
        let applied = tool_trace::stop();
        let segments = segment_trace::stop();
        if out.lines().filter(|l| l.starts_with("ok")).count() < 10 {
            fail!("the run was not completed", out);
        }
        let expected = [
            (ToolActions { cutter: Some(CutterState::Clockwise(100)), ..ToolActions::NONE }, 15.0),
            (
                ToolActions {
                    cutter: Some(CutterState::Off),
                    fan_extra1: Some(100),
                    ..ToolActions::NONE
                },
                20.0,
            ),
            (ToolActions { fan_extra1: Some(0), ..ToolActions::NONE }, 25.0),
        ];
        if applied.len() != expected.len() {
            fail!("unexpected tool actions", applied);
        }
        for ((actions, steps), (expected_actions, x)) in applied.iter().zip(expected.iter()) {
            if actions != expected_actions {
                fail!(alloc::format!("unexpected tool actions at X{}", x), applied);
            }
            // Exactly where the move before them ended
            if steps[0] != steps_at(*x) || steps[1] != origin[1] || steps[2] != origin[2] {
                fail!(
                    alloc::format!("tool actions applied off the junction at X{} ({} steps)", x, steps_at(*x)),
                    applied
                );
            }
        }
        // The junctions with tool actions (X15, X20, X25) are chained: the moves do not stop
        if segments.len() != 5 {
            fail!("unexpected segments", segments);
        }
        for k in 1..4 {
            let (before, after) = (segments[k], segments[k + 1]);
            if !(before.v_exit > before.v_rest * 1.05) || (before.v_exit - after.v_enter).abs() > 1e-3 {
                fail!(alloc::format!("the motion stopped at the junction {}", k), segments);
            }
        }
        let state = STEP_DRIVER.applied_tools();
        if state.cutter != Some(CutterState::Off) || state.fan_extra1 != Some(0) || laser_power!() != 0.0 {
            fail!("unexpected tool state after the run", state);
        }

        // Alone (nothing queued nor moving): applied right away
        exchange!("M3 S127.5\n");
        exchange!("M400\n");
        if (laser_power!() - 50.0).abs() > 1.5 {
            fail!("M3 S127.5 is 50%", laser_power!());
        }
        exchange!("M5\n");
        exchange!("M7\n");
        exchange!("M8\n");
        exchange!("M400\n");
        let state = STEP_DRIVER.applied_tools();
        if laser_power!() != 0.0 || state.coolant_mist != Some(hwa::controllers::Switch::On) || state.coolant_flood != Some(hwa::controllers::Switch::On) {
            fail!("M5/M7/M8 not applied", (laser_power!(), state));
        }
        exchange!("M9\n");
        exchange!("M400\n");
        let state = STEP_DRIVER.applied_tools();
        if state.coolant_mist != Some(hwa::controllers::Switch::Off) || state.coolant_flood != Some(hwa::controllers::Switch::Off) {
            fail!("M9 not applied", state);
        }

        // In dry run the laser is never turned on (the head would stay still)
        exchange!("M37 S1\n");
        exchange!("M3 S255\n");
        exchange!("M400\n");
        let dry_run_power = laser_power!();
        exchange!("M37 S0\n");
        if dry_run_power != 0.0 {
            fail!("the laser was turned on in dry run", dry_run_power);
        }

        // M410 (quick stop) turns the laser off
        exchange!("M3 S255\n");
        exchange!("M400\n");
        if laser_power!() != 100.0 {
            fail!("M3 S255 is 100%", laser_power!());
        }
        exchange!("M410\n");
        if laser_power!() != 0.0 {
            fail!("M410 left the laser on", laser_power!());
        }

        // With the steppers parked (the step executor idle and its ticker paused): applied right
        // away as well
        let t0 = Instant::now();
        while !processor
            .motion_planner
            .motion_driver()
            .lock()
            .await
            .step_actuator()
            .enabled_steppers()
            .is_empty()
        {
            if t0.elapsed() > Duration::from_secs(20) {
                fail!("the drivers were not parked", ());
            }
            Timer::after(Duration::from_millis(250)).await;
        }
        exchange!("M3 S255\n");
        exchange!("M400\n");
        if laser_power!() != 100.0 {
            fail!("M3 S255 not applied with the steppers parked", laser_power!());
        }
        exchange!("M5\n");
        exchange!("M400\n");
        if laser_power!() != 0.0 {
            fail!("M5 not applied with the steppers parked", laser_power!());
        }
        #[cfg(feature = "with-input-shaping")]
        processor.motion_planner.motion_config().set_input_shaping(shaping);
        end_test(test_name);
    }

    // Separator
    hwa::info!("##");

    // T33b: the coolant output (with-coolant): a single output, on while mist (M7) or flood (M8) is
    // on, off with M9. Queued with the motion: switched when the motion queued before it is done.
    // A quick stop (M410) turns it off
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-port-1",
        feature = "with-motion",
        feature = "with-x-axis",
        feature = "with-coolant",
        not(feature = "with-motion-core-xy-kinematics"),
        not(feature = "with-motion-delta-kinematics"),
        not(feature = "with-motion-anthropomorphic-kinematics")
    ))]
    {
        let test_name = "T33b [Coolant output (M7/M8/M9)]";
        begin_test(test_name);
        use embassy_time::Duration;
        macro_rules! fail {
            ($what:expr, $out:expr) => {{
                hwa::error!("{}: {}: {:?}", test_name, $what, $out);
                finish_task(Err(test_name));
                return;
            }};
        }
        macro_rules! exchange {
            ($line:expr) => {{
                let out = serial_until($line, "ok", Duration::from_secs(20)).await;
                if !out.lines().any(|l| l.starts_with("ok")) {
                    fail!(alloc::format!("{:?} failed", $line), out);
                }
                out
            }};
        }
        macro_rules! coolant_power {
            () => {
                processor._coolant.lock().await.get_power()
            };
        }
        macro_rules! expect_coolant {
            ($power:expr, $what:expr) => {{
                if coolant_power!() != $power {
                    fail!($what, coolant_power!());
                }
            }};
        }
        #[cfg(feature = "with-ps-on")]
        exchange!("M80\n");
        exchange!("G28\n");
        exchange!("G90\n");
        exchange!("G1 X10 F3000\n");
        exchange!("M400\n");
        expect_coolant!(0.0, "the coolant is off at start");
        exchange!("M7\n");
        exchange!("M400\n");
        expect_coolant!(100.0, "M7 (mist) turns the coolant on");
        exchange!("M8\n");
        exchange!("M400\n");
        expect_coolant!(100.0, "M7 + M8");
        exchange!("M9\n");
        exchange!("M400\n");
        expect_coolant!(0.0, "M9 turns the coolant off");
        exchange!("M8\n");
        exchange!("M400\n");
        expect_coolant!(100.0, "M8 (flood) turns the coolant on");
        exchange!("M9\n");
        exchange!("M400\n");
        expect_coolant!(0.0, "M9 after M8");
        // Queued with the motion: on once the move before it is done (40 mm at 50 mm/s), not when
        // the command is received
        exchange!("G1 X50 F3000\n");
        exchange!("M8\n");
        let early = coolant_power!();
        exchange!("M400\n");
        if early != 0.0 {
            fail!("M8 applied before the motion queued before it was done", early);
        }
        expect_coolant!(100.0, "M8 queued with the motion was not applied");
        // A quick stop turns it off right away
        exchange!("M410\n");
        expect_coolant!(0.0, "M410 left the coolant on");
        end_test(test_name);
    }

    // Separator
    hwa::info!("##");

    // T34: the laser dynamic power (M4) follows the speed relative to the programmed one: it
    // ramps up with the acceleration from the first step of the move, holds the requested power
    // at the programmed speed, ramps down with the braking and is off once stopped (exactly at the
    // end of the move). Scaled by M220, off during the rapids (G0). M3 keeps a constant power, off
    // exactly over the rapids (as GRBL laser mode)
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-port-1",
        feature = "with-motion",
        feature = "with-x-axis",
        feature = "with-y-axis",
        feature = "with-laser-or-spindle",
        not(feature = "with-motion-core-xy-kinematics"),
        not(feature = "with-motion-delta-kinematics"),
        not(feature = "with-motion-anthropomorphic-kinematics")
    ))]
    {
        let test_name = "T34 [Laser dynamic power (M4)]";
        begin_test(test_name);
        use embassy_time::Duration;
        use hwa::controllers::{step_trace, tool_trace};
        macro_rules! fail {
            ($what:expr, $out:expr) => {{
                hwa::error!("{}: {}: {:?}", test_name, $what, $out);
                finish_task(Err(test_name));
                return;
            }};
        }
        macro_rules! run {
            ($lines:expr, $n:expr) => {{
                let out = serial_oks($lines, $n, Duration::from_secs(30)).await;
                if out.lines().filter(|l| l.starts_with("ok")).count() < $n {
                    fail!(alloc::format!("{:?} failed", $lines), out);
                }
            }};
        }
        macro_rules! laser_power {
            () => {
                processor._laser.lock().await.get_power()
            };
        }
        #[cfg(feature = "with-ps-on")]
        run!("M80\n", 1);
        run!("G28\n", 1);
        run!("G90\nG1 X10 Y10 F3000\nM400\n", 3);
        // The laser power follows the commanded motion: with input shaping the shaped axes lag it
        // (the time centroid of the shaper), so the power is checked against the steps without it
        #[cfg(feature = "with-input-shaping")]
        let shaping = processor.motion_planner.motion_config().get_input_shaping();
        #[cfg(feature = "with-input-shaping")]
        run!("M593 F0\n", 1);
        let spm_x = processor
            .motion_planner
            .motion_config()
            .get_steps_per_space_unit_as_vector()
            .get_coord(hwa::CoordSel::X)
            .map(|v| v.to_f64())
            .unwrap_or(0.0);
        let origin = step_trace::current();
        let steps_at = |x: f64| origin[0] + ((x - 10.0) * spm_x).round() as i64;

        // A long move at the programmed speed
        tool_trace::start_laser();
        run!("M4 S255\nG1 X60 F3000\nM400\n", 3);
        let ramp = tool_trace::stop_laser();
        let peak = ramp.iter().map(|(p, _)| *p).max().unwrap_or(0);
        if ramp.len() < 4 || !(980..=1000).contains(&peak) {
            fail!("no full power at the programmed speed", ramp);
        }
        let (first, last) = (ramp[0], ramp[ramp.len() - 1]);
        // From the first step of the move, below the full power (accelerating from rest)
        if first.0 == 0 || first.0 >= peak || first.1[0] != origin[0] {
            fail!("the power does not ramp up from the start of the move", ramp);
        }
        // Down with the braking, and off exactly where the move ends
        if ramp[ramp.len() - 2].0 >= peak || last.0 != 0 || last.1[0] != steps_at(60.0) {
            fail!("the power does not ramp down to off at the end of the move", ramp);
        }
        if laser_power!() != 0.0 {
            fail!("the laser is on while stopped", laser_power!());
        }

        // M220 S50: half the speed, half the power (the same energy per unit of length)
        tool_trace::start_laser();
        run!("M220 S50\nG1 X10 F3000\nM400\nM220 S100\n", 4);
        let ramp = tool_trace::stop_laser();
        let peak = ramp.iter().map(|(p, _)| *p).max().unwrap_or(0);
        if !(470..=510).contains(&peak) {
            fail!("the power does not follow the M220 speed rate", ramp);
        }

        // Rapids: off
        tool_trace::start_laser();
        run!("G0 X60\nM400\n", 2);
        let ramp = tool_trace::stop_laser();
        if ramp.iter().any(|(p, _)| *p != 0) {
            fail!("the laser was on during a rapid", ramp);
        }

        // M3: constant power, not scaled by the speed, and off exactly over a rapid: from its first
        // step (X10) to its end (X60), where the cutting move after it turns it on again
        tool_trace::start_laser();
        run!("M3 S255\nG1 X10 F3000\nG0 X60\nG1 X10 F3000\nM400\n", 5);
        let ramp = tool_trace::stop_laser();
        let expected = [(0u16, steps_at(10.0)), (1000u16, steps_at(60.0))];
        if ramp.len() != expected.len()
            || ramp.iter().zip(expected.iter()).any(|((p, s), (ep, es))| p != ep || s[0] != *es)
        {
            fail!("M3 is not a constant power off over the rapids", (ramp, expected));
        }
        // Kept while stopped
        if laser_power!() != 100.0 {
            fail!("M3 is not kept while stopped", laser_power!());
        }
        run!("M5\nM400\n", 2);
        if laser_power!() != 0.0 {
            fail!("M5 did not turn the laser off", laser_power!());
        }
        #[cfg(feature = "with-input-shaping")]
        processor.motion_planner.motion_config().set_input_shaping(shaping);
        end_test(test_name);
    }

    // Separator
    hwa::info!("##");

    // T35: selective homing (Marlin's, with Z_SAFE_HOMING): `G28 X Y` homes X and Y and parks
    // them at the minimum of their travel (not at the safe homing point of the probe), raising Z
    // first (up to the homing height above the bed when Z is known, never lower); `G28 Z` needs X
    // and Y known, samples Z at the safe homing point and ends as the full homing (X and Y parked);
    // with the three axes it is the full homing
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-port-1",
        feature = "with-motion",
        not(feature = "with-motion-anthropomorphic-kinematics"),
        feature = "with-x-axis",
        feature = "with-y-axis",
        feature = "with-z-axis"
    ))]
    {
        let test_name = "T35 [Selective homing (G28 X Y, G28 Z)]";
        begin_test(test_name);
        use embassy_time::Duration;
        let wait = Duration::from_secs(30);
        macro_rules! fail {
            ($what:expr, $out:expr) => {{
                hwa::error!("{}: {}: {:?}", test_name, $what, $out);
                finish_task(Err(test_name));
                return;
            }};
        }
        macro_rules! answered {
            ($line:expr, $what:expr) => {{
                let out = serial_exchange_timeout($line, wait).await;
                if !out.lines().any(|l| l.starts_with("ok")) || out.contains("rror") {
                    fail!($what, out);
                }
                out
            }};
        }
        // The current logical position (X, Y, Z)
        macro_rules! position {
            () => {{
                let p = processor.motion_planner.motion_status().get_current_position().world_pos;
                let c = |v: Option<Real>| v.unwrap_or(math::ZERO).to_f64();
                (c(p.x), c(p.y), c(p.z))
            }};
        }
        let near = |a: f64, b: Option<Real>| b.is_some_and(|b| (a - b.to_f64()).abs() < 1e-2);
        // The planned logical position (X, Y): a park is planned as soon as G28 is answered
        macro_rules! planned {
            () => {{
                let p = processor.motion_planner.motion_status().get_last_planned_position().world_pos;
                let c = |v: Option<Real>| v.unwrap_or(math::ZERO).to_f64();
                (c(p.x), c(p.y))
            }};
        }
        // A homing: answered when it ends, the park (a planned move queued behind it) is checked
        // as planned then, and the position read once it ended (M400)
        macro_rules! homing {
            ($line:expr, $what:expr, $park:expr) => {{
                answered!($line, $what);
                let (px, py) = planned!();
                if let Some((x, y)) = $park {
                    if !near(px, x) || !near(py, y) {
                        fail!("the park was not planned behind the homing", ($line, (px, py)));
                    }
                }
                answered!("M400\n", "M400 failed");
            }};
        }
        #[cfg(feature = "with-ps-on")]
        let _ = serial_until("M80\n", "ok", wait).await;
        let _ = serial_until("M206 X0 Y0 Z0\n", "ok", wait).await;
        let cfg = processor.motion_planner.motion_config().clone();
        let home = cfg.get_logical_homing_point();
        // Where the homing parks X and Y: the minimum of their travel (the homing point), also
        // when homed towards their maximum
        let park = home;
        let parked = Some((park.x, park.y));
        // Where the X/Y homed are left by the homing itself: their end-stops (the end of the
        // travel for those homed towards their maximum)
        let endstops = cfg.logical_from_native(&cfg.get_native_endstop_position());
        // After the full homing: X and Y parked, Z the clearance above the bed (as at the safe
        // homing point, where it was sampled)
        let post = cfg.get_safe_homing_point();
        let post = post.with_coord(hwa::CoordSel::X, park.x).with_coord(hwa::CoordSel::Y, park.y);
        let raise = hwa::drivers::motion_driver::homing_z_raise();
        // The position is unknown (as after power on)
        processor.motion_planner.motion_status().invalidate_position();
        expect_err("G28 Z with X and Y unknown: Home XY first");
        let out = serial_exchange_timeout("G28 Z\n", wait).await;
        if !out.contains("Home XY first") || !out.contains("rror") {
            fail!("G28 Z was accepted with X and Y unknown", out);
        }
        // X and Y: homed and left at their end-stops. Z is still unknown: no park, no moves
        homing!("G28 X Y\n", "G28 X Y failed", None::<(Option<Real>, Option<Real>)>);
        let head = printhor_hwi_native::simulation::head_position();
        let at_endstops = {
            use printhor_hwi_native::simulation::{Axis, end_stop_active};
            end_stop_active(Axis::X) && end_stop_active(Axis::Y)
        };
        let (x, y, _) = position!();
        if !at_endstops || !near(x, endstops.x) || !near(y, endstops.y) {
            fail!("G28 X Y did not leave X and Y at their end-stops", (head, x, y));
        }
        if processor.motion_planner.motion_status().get_last_planned_position().is_set {
            fail!("the position is set with Z unknown", position!());
        }
        expect_err("G1 with Z unknown: homing required");
        let out = serial_exchange("G1 X10 F3000\n").await;
        if !out.contains("HomingRequired") {
            fail!("a move was accepted with Z unknown", out);
        }
        // Z: sampled at the safe homing point (the probe over the bed center), then X and Y
        // parked, as the full homing
        homing!("G28 Z\n", "G28 Z failed", parked);
        let (x, y, z) = position!();
        if !near(x, post.x) || !near(y, post.y) || !near(z, post.z) {
            fail!("G28 Z did not end as the full homing", ((x, y, z), post));
        }
        if !processor.motion_planner.motion_status().is_homed() {
            fail!("not homed after G28 X Y and G28 Z", position!());
        }
        // Homed and low: Z up to the homing height above the bed, X and Y homed and parked
        answered!("G1 X40 Y40 Z0.5 F3000\n", "G1 failed");
        homing!("G28 X Y\n", "G28 X Y failed", parked);
        let (x, y, z) = position!();
        let bed = home.z.unwrap_or(math::ZERO);
        if !near(x, park.x) || !near(y, park.y) || !near(z, Some(bed + raise)) {
            fail!("G28 X Y (homed) did not raise Z to the homing height", (x, y, z));
        }
        // Never lowered
        answered!("G1 Z50 F600\n", "G1 failed");
        homing!("G28 X\n", "G28 X failed", parked);
        let (x, y, z) = position!();
        if !near(x, park.x) || !near(y, park.y) || !near(z, Some(bed + Real::from_f32(50.0))) {
            fail!("G28 X moved Z down (or Y)", (x, y, z));
        }
        // Still homed: moves are allowed
        answered!("G1 X20 Y20 F3000\n", "G1 after a selective homing failed");
        // The three axes: the full homing
        homing!("G28 X Y Z\n", "G28 X Y Z failed", parked);
        let (x, y, z) = position!();
        if !near(x, post.x) || !near(y, post.y) || !near(z, post.z) {
            fail!("G28 X Y Z did not end as the full homing", ((x, y, z), post));
        }
        end_test(test_name);
    }

    // Separator
    hwa::info!("##");

    // T36: volumetric extrusion (M200, Marlin's semantics): on by default with a 1.75 mm filament
    // (with-volumetric-extrusion, Marlin's VOLUMETRIC_DEFAULT_ON); `D` sets the filament diameter
    // and enables it (`D0` disables it), `S` enables or disables it, `L` limits the volumetric
    // flow; reported by M200 and M503, reset by M502
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-port-1",
        feature = "with-motion",
        feature = "with-volumetric-extrusion"
    ))]
    {
        let test_name = "T36 [Volumetric extrusion (M200)]";
        begin_test(test_name);
        let cfg = processor.motion_planner.motion_config().clone();
        macro_rules! check {
            ($line:expr, $must:expr) => {
                expect_err_if($line, $must);
                if let Err(e) = serial_expect($line, $must).await {
                    hwa::error!("{}: {}", test_name, e.as_str());
                    finish_task(Err(test_name));
                    return;
                }
            };
        }
        macro_rules! ensure {
            ($cond:expr, $what:expr) => {
                if !$cond {
                    hwa::error!("{}: {} ({:?})", test_name, $what, cfg.get_volumetric());
                    finish_task(Err(test_name));
                    return;
                }
            };
        }
        let area = |d: f64| core::f64::consts::PI * d * d / 4.0;
        let e_factor = |expected: f64| (cfg.get_e_factor().to_f64() - expected).abs() < 1e-4 * expected;
        check!("M221 S100\n", &["ok"]);
        // On by default (an earlier scenario may have changed it: M502 restores it), and supported
        // as Marlin reports it
        check!("M502\n", &["ok"]);
        check!("M200\n", &["M200 S1 D1.75 L0.00", "ok"]);
        ensure!(cfg.get_volumetric().enabled && e_factor(1.0 / area(1.75)), "volumetric extrusion off by default");
        #[cfg(feature = "marlin-compat")]
        check!("M115\n", &["Cap:VOLUMETRIC:1"]);
        // D: diameter, enabled
        check!("M200 D2.85\n", &["ok"]);
        ensure!(cfg.get_volumetric().enabled && e_factor(1.0 / area(2.85)), "M200 D2.85");
        check!("M200\n", &["M200 S1 D2.85 L0.00"]);
        // S0 / S1: the diameter is kept
        check!("M200 S0\n", &["ok"]);
        ensure!(!cfg.get_volumetric().enabled && e_factor(1.0), "M200 S0");
        check!("M200 S1\n", &["ok"]);
        ensure!(cfg.get_volumetric().enabled && e_factor(1.0 / area(2.85)), "M200 S1");
        // D0 disables it (even with S1)
        check!("M200 D0 S1\n", &["ok"]);
        ensure!(!cfg.get_volumetric().enabled, "M200 D0 S1");
        // L: the max volumetric flow, a max filament speed
        check!("M200 S1 D1.75 L5\n", &["ok"]);
        ensure!(
            cfg.get_volumetric().max_filament_speed().is_some_and(|v| (v.to_f64() - 5.0 / area(1.75)).abs() < 1e-4),
            "M200 L5"
        );
        check!("M200 L25\n", &["?L value out of range (0-20)."]);
        ensure!(cfg.get_volumetric().limit == hwa::math::FIVE, "an out of range L changed the limit");
        // The maximum (VOLUMETRIC_EXTRUDER_LIMIT_MAX, 20 by default) is taken
        check!("M200 L20\n", &["ok"]);
        ensure!(cfg.get_volumetric().limit == hwa::math::TWENTY, "M200 L20 (the maximum)");
        check!("M200 L5\n", &["ok"]);
        // A single extruder
        check!("M200 T1 S0\n", &["M200 Invalid extruder 1"]);
        ensure!(cfg.get_volumetric().enabled, "M200 T1 changed the extruder 0");
        // The flow percentage still applies
        check!("M221 S90\n", &["ok"]);
        ensure!(e_factor(0.9 / area(1.75)), "M221 with volumetric extrusion");
        check!("M503\n", &["Filament settings:", "M200 S1 D1.75 L5.00"]);
        check!("M502\n", &["ok"]);
        ensure!(
            cfg.get_volumetric().enabled && cfg.get_volumetric().limit.is_zero() && e_factor(1.0 / area(1.75)),
            "M502 did not reset the volumetric extrusion"
        );
        check!("M503\n", &["Filament settings:", "M200 S1 D1.75 L0.00"]);
        // Disabled, it is still supported
        check!("M200 S0\n", &["ok"]);
        check!("M503\n", &["Filament settings (Disabled):", "M200 S0 D1.75 L0.00"]);
        #[cfg(feature = "marlin-compat")]
        check!("M115\n", &["Cap:VOLUMETRIC:1"]);
        check!("M200 S1\n", &["ok"]);
        end_test(test_name);
    }

    // Separator
    hwa::info!("##");

    // T37: a whole PID autotune (M303) on the simulated heaters: reported as Marlin does (cycles,
    // temperatures, outcome), answered at its end; the constants are applied only with `U1`, and
    // the heater is left off. Faster heaters than the default ones, so that it does not take long
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-port-1",
        feature = "with-hot-end"
    ))]
    {
        let test_name = "T37 [PID autotune (M303)]";
        begin_test(test_name);
        use embassy_time::Duration;
        use printhor_hwi_native::simulation::{self, Heater, ThermalProfile};
        macro_rules! fail {
            ($what:expr, $out:expr) => {{
                hwa::error!("{}: {}: {:?}", test_name, $what, $out);
                finish_task(Err(test_name));
                return;
            }};
        }
        // The value of a `#define DEFAULT_<name> <value>` line
        let reported = |out: &str, name: &str| {
            let prefix = alloc::format!("#define DEFAULT_{} ", name);
            out.lines()
                .find_map(|l| l.strip_prefix(prefix.as_str()))
                .and_then(|v| v.trim().parse::<f32>().ok())
        };
        #[cfg(feature = "with-ps-on")]
        let _ = serial_until("M80\n", "ok", Duration::from_secs(5)).await;
        simulation::configure_heater(
            Heater::HotEnd,
            ThermalProfile {
                initial_c: 95.0,
                cooling_coefficient: 0.08,
                ..ThermalProfile::HOT_END
            },
        );
        let default_pid = processor.hot_end.lock().await.get_pid();
        let out = serial_oks("M303 E0 S100 C3 U1\n", 1, Duration::from_secs(240)).await;
        for must in [
            "PID Autotune start\n",
            " bias: ",
            " d: ",
            " min: ",
            " max: ",
            " Ku: ",
            " Tu: ",
            " Classic PID\n",
            " Kp: ",
            " Ki: ",
            " Kd: ",
            "PID Autotune finished! Put the last Kp, Ki and Kd constants from below into Configuration.h\n",
            // The temperatures, every 2 s
            " T:",
        ] {
            if !out.contains(must) {
                fail!(alloc::format!("{:?} not reported", must), out);
            }
        }
        let finished = out.find("PID Autotune finished!");
        let answered = out.find("\nok");
        if finished.is_none() || answered.is_none() || answered < finished {
            fail!("M303 was answered before its end", out);
        }
        // U1: the constants reported are applied
        let (kp, ki, kd) = processor.hot_end.lock().await.get_pid();
        let close = |v: f32, name: &str| reported(&out, name).is_some_and(|r| (r - v).abs() <= 0.006 + 1e-4 * v.abs());
        if !close(kp, "Kp") || !close(ki, "Ki") || !close(kd, "Kd") || (kp, ki, kd) == default_pid {
            fail!("U1 did not apply the constants reported", ((kp, ki, kd), out));
        }
        {
            let h = processor.hot_end.lock().await;
            if h.is_on() || h.get_target_temp() != 0.0 {
                fail!("the heater was left on", Real::from_f32(h.get_target_temp()));
            }
        }
        processor.hot_end.lock().await.reset_pid();
        simulation::configure_heater(Heater::HotEnd, ThermalProfile::HOT_END);

        // Without U1 (Marlin's default), only reported. The bed: the "no overshoot" rule
        #[cfg(feature = "with-hot-bed")]
        {
            simulation::configure_heater(
                Heater::HotBed,
                ThermalProfile {
                    initial_c: 43.0,
                    cooling_coefficient: 0.1,
                    ..ThermalProfile::HOT_BED
                },
            );
            let bed_pid = processor.hot_bed.lock().await.get_pid();
            let out = serial_oks("M303 E-1 S45 C3\n", 1, Duration::from_secs(240)).await;
            if !out.contains(" No overshoot\n") || reported(&out, "bedKp").is_none() || reported(&out, "bedKd").is_none() {
                fail!("the bed autotune was not reported", out);
            }
            if processor.hot_bed.lock().await.get_pid() != bed_pid {
                fail!("the constants were applied without U1", out);
            }
            simulation::configure_heater(Heater::HotBed, ThermalProfile::HOT_BED);
        }
        end_test(test_name);
    }

    // Separator
    hwa::info!("##");

    // T38: pressure advance (M900, Marlin's linear advance; M572, RepRapFirmware's): 0.5 s by
    // default; `K` sets it (0-10), reported by M900 and M503, reset by M502, synchronized with the
    // motion (each move takes the K in effect when planned). The same extrusions with and without K: with it,
    // the extruder retracts while braking (the pressure relief); without it, never. Neither the
    // other axes nor the extruder steps differ in the end: the head visits the same step lattice
    // positions and, stopped, the extruder is at its nominal position (no step lost nor added)
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-port-1",
        feature = "with-motion",
        feature = "with-pressure-advance",
        feature = "with-x-axis",
        feature = "with-y-axis"
    ))]
    {
        let test_name = "T38 [Pressure advance (M900)]";
        begin_test(test_name);
        use embassy_time::Duration;
        use hwa::controllers::step_trace;
        let cfg = processor.motion_planner.motion_config().clone();
        macro_rules! check {
            ($line:expr, $must:expr) => {
                expect_err_if($line, $must);
                if let Err(e) = serial_expect($line, $must).await {
                    hwa::error!("{}: {}", test_name, e.as_str());
                    finish_task(Err(test_name));
                    return;
                }
            };
        }
        macro_rules! ensure {
            ($cond:expr, $what:expr, $out:expr) => {
                if !$cond {
                    hwa::error!("{}: {}: {:?}", test_name, $what, $out);
                    finish_task(Err(test_name));
                    return;
                }
            };
        }
        let k_is = |k: f64| (cfg.get_pressure_advance().to_f64() - k).abs() < 1e-6;
        // 0.5 s by default (an earlier scenario may have changed it: M502 restores it)
        check!("M502\n", &["ok"]);
        check!("M900\n", &["echo:Advance K=0.5", "ok"]);
        ensure!(k_is(0.5), "the default pressure advance is not 0.5", cfg.get_pressure_advance());
        check!("M900 K0.05\n", &["ok"]);
        ensure!(k_is(0.05), "M900 K0.05", cfg.get_pressure_advance());
        check!("M900\n", &["echo:Advance K=0.05"]);
        // Out of range (Marlin's 0 to 10) or another extruder: nothing changes
        check!("M900 K11\n", &["?K value out of range (0-10)."]);
        check!("M900 K-0.1\n", &["?K value out of range (0-10)."]);
        #[cfg(not(multi_extruder))]
        check!("M900 T1 K0.2\n", &["?T value out of range."]);
        // With more extruders, they share the factor: any of them sets it (the simulator drives
        // four at most: T9 is not one)
        #[cfg(multi_extruder)]
        {
            check!("M900 T9 K0.2\n", &["?T value out of range."]);
            check!("M900 T1 K0.07\n", &["ok"]);
            ensure!(k_is(0.07), "M900 T1 K0.07", cfg.get_pressure_advance());
        }
        check!("M900 T0 K0.06\n", &["ok"]);
        ensure!(k_is(0.06), "M900 T0 K0.06", cfg.get_pressure_advance());
        check!("M503\n", &["Linear Advance:", "M900 K0.06"]);
        check!("M502\n", &["ok"]);
        ensure!(k_is(0.5), "M502 did not reset K", cfg.get_pressure_advance());
        check!("M503 S0\n", &["M900 K0.5"]);

        // The same extrusions without and with K, from the same point
        #[cfg(feature = "with-ps-on")]
        let _ = serial_until("M80\n", "ok", Duration::from_secs(5)).await;
        let out = serial_until("G28\n", "ok", Duration::from_secs(30)).await;
        ensure!(out.lines().any(|l| l.starts_with("ok")), "G28 failed", out);
        #[cfg(feature = "with-hot-end")]
        check!("M302 P1\n", &["ok"]);
        check!("M83\n", &["ok"]);
        check!("M221 S100\n", &["ok"]);
        // E in filament lengths (volumetric extrusion is on by default)
        #[cfg(feature = "with-volumetric-extrusion")]
        check!("M200 S0\n", &["ok"]);
        check!("G90\n", &["ok"]);
        let out = serial_oks("G1 X20 Y20 F6000\nM400\n", 2, Duration::from_secs(20)).await;
        ensure!(out.lines().filter(|l| l.starts_with("ok")).count() == 2, "move to the start", out);
        // 5 mm of filament: 2000 steps at 400 steps/mm (a whole number of steps per move)
        let spm_e = cfg
            .get_steps_per_space_unit_as_vector()
            .get_coord(hwa::CoordSel::E)
            .map_or(0.0, |v| v.to_f64());
        let nominal = (5.0 * spm_e).round() as i64;
        let mut runs: alloc::vec::Vec<(i64, i64, alloc::vec::Vec<step_trace::Steps>)> = alloc::vec::Vec::new();
        for k in ["0", "0.2"] {
            check!(alloc::format!("M900 K{}\n", k).as_str(), &["ok"]);
            let (e0, back0) = step_trace::extruder();
            let _ = step_trace::start();
            let out = serial_oks(
                "G1 X60 E2 F3000\nG1 Y40 E1\nG1 X20 E2\nG1 Y20\nM400\n",
                5,
                Duration::from_secs(30),
            )
            .await;
            let lattice = step_trace::stop();
            ensure!(out.lines().filter(|l| l.starts_with("ok")).count() == 5, "the extrusions did not complete", out);
            let (e1, back1) = step_trace::extruder();
            runs.push((e1 - e0, back1 - back0, lattice));
        }

        // M900 is synchronized with the motion: each move takes the K in effect when it is planned
        // (in G-code order). A K given after some extrusions still queued (the host gets the `ok` of
        // a move as soon as it is queued) does not change them; the moves after it take it
        let two_extrusions = |k_after: &str| {
            alloc::format!("G1 X60 E2 F3000\nG1 X20 E2\nM900 K{}\nM400\n", k_after)
        };
        let nominal_two = (4.0 * spm_e).round() as i64;
        check!("M900 K0\n", &["ok"]);
        let (e0, back0) = step_trace::extruder();
        let out = serial_oks(two_extrusions("0.2").as_str(), 4, Duration::from_secs(30)).await;
        ensure!(out.lines().filter(|l| l.starts_with("ok")).count() == 4, "the extrusions did not complete", out);
        let (e1, back1) = step_trace::extruder();
        ensure!(back1 == back0, "a K given after the queued extrusions changed them (backward steps)", back1 - back0);
        ensure!(e1 - e0 == nominal_two, "extruder steps (K 0, then 0.2 after the moves)", (e1 - e0, nominal_two));
        ensure!(k_is(0.2), "M900 K0.2 after the queued moves", cfg.get_pressure_advance());
        let (e0, back0) = step_trace::extruder();
        let out = serial_oks(two_extrusions("0").as_str(), 4, Duration::from_secs(30)).await;
        ensure!(out.lines().filter(|l| l.starts_with("ok")).count() == 4, "the extrusions did not complete", out);
        let (e1, back1) = step_trace::extruder();
        ensure!(back1 > back0, "the K given before the queued extrusions was not applied to them", back1 - back0);
        ensure!(e1 - e0 == nominal_two, "extruder steps (K 0.2, then 0 after the moves)", (e1 - e0, nominal_two));

        // M572 (RepRapFirmware, Prusa): the same factor, `S` in seconds, extruder `D0` only
        check!("M572 S0.07\n", &["ok"]);
        ensure!(k_is(0.07), "M572 S0.07", cfg.get_pressure_advance());
        check!("M572\n", &["echo:Advance K=0.07", "ok"]);
        check!("M900\n", &["echo:Advance K=0.07"]);
        check!("M572 D0 S0.08\n", &["ok"]);
        ensure!(k_is(0.08), "M572 D0 S0.08", cfg.get_pressure_advance());
        #[cfg(not(multi_extruder))]
        check!("M572 D1 S0.2\n", &["?D value out of range."]);
        #[cfg(multi_extruder)]
        check!("M572 D9 S0.2\n", &["?D value out of range."]);
        check!("M572 S11\n", &["?S value out of range (0-10)."]);
        ensure!(k_is(0.08), "an M572 out of range changed K", cfg.get_pressure_advance());
        check!("M900 K0\n", &["ok"]);
        #[cfg(feature = "with-volumetric-extrusion")]
        check!("M200 S1\n", &["ok"]);
        #[cfg(feature = "with-hot-end")]
        check!("M302 P0\n", &["ok"]);
        let (without, with) = (&runs[0], &runs[1]);
        hwa::info!(
            "{}: extruder steps (net, backwards): without K {:?}, with K {:?}; nominal {}",
            test_name,
            (without.0, without.1),
            (with.0, with.1),
            nominal
        );
        ensure!(without.0 == nominal && without.1 == 0, "extruder steps without K (net, backwards)", (without.0, without.1, nominal));
        ensure!(with.0 == nominal, "the extruder is not at its nominal position after the stop (net steps)", (with.0, nominal));
        ensure!(with.1 > 0, "the extruder never retracted while braking with K", with.1);
        ensure!(without.2 == with.2, "the head moved differently with K", (without.2.len(), with.2.len()));
        end_test(test_name);
    }

    // Separator
    hwa::info!("##");

    // T39: input shaping (M593, Marlin's semantics plus the type `T`): the defaults (ZVD, 40.01 Hz,
    // damping 0.15: tuned with s_plot, see DEFAULT_INPUT_SHAPING_TYPE), validated, reported by M593
    // and M503, reset by M502. The same square
    // with sharp corners at speed with and without shaping: the shaped path differs (the corners
    // are cut) but ends exactly on the same steps, the position being the one of the steps. Also
    // when M410 stops a shaped move halfway (the motors lag the commanded motion)
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-port-1",
        feature = "with-motion",
        feature = "with-input-shaping",
        not(feature = "with-motion-core-xy-kinematics"),
        not(feature = "with-motion-delta-kinematics"),
        not(feature = "with-motion-anthropomorphic-kinematics")
    ))]
    {
        let test_name = "T39 [Input shaping (M593)]";
        begin_test(test_name);
        use crate::motion::{ShaperConfig, ShaperKind};
        use embassy_time::{Duration, Timer};
        use hwa::controllers::step_trace;
        use printhor_hwi_native::test_hooks;
        let cfg = processor.motion_planner.motion_config().clone();
        let status = processor.motion_planner.motion_status().clone();
        macro_rules! check {
            ($line:expr, $must:expr) => {
                expect_err_if($line, $must);
                if let Err(e) = serial_expect($line, $must).await {
                    hwa::error!("{}: {}", test_name, e.as_str());
                    finish_task(Err(test_name));
                    return;
                }
            };
        }
        macro_rules! ensure {
            ($cond:expr, $what:expr, $out:expr) => {
                if !$cond {
                    hwa::error!("{}: {}: {:?}", test_name, $what, $out);
                    finish_task(Err(test_name));
                    return;
                }
            };
        }
        let is = |s: ShaperConfig, kind: ShaperKind, f: f64, d: f64| {
            s.kind == kind && (s.frequency.to_f64() - f).abs() < 1e-4 && (s.damping.to_f64() - d).abs() < 1e-4
        };
        // The defaults
        check!("M593\n", &["Input Shaping:", "M593 X F40.01 D0.15 T3", "M593 Y F40.01 D0.15 T3", "ok"]);
        // The axes given only
        check!("M593 Y F55.5 D0.1 T2\n", &["ok"]);
        let [x, y] = cfg.get_input_shaping();
        ensure!(is(x, ShaperKind::Zvd, 40.01, 0.15) && is(y, ShaperKind::Mzv, 55.5, 0.1), "M593 Y", (x, y));
        // Out of range: nothing changes
        check!("M593 F10\n", &["?Frequency (F) must be greater than 20.00 or 0 to disable"]);
        check!("M593 D0.7\n", &["?Zeta (D) value out of range (0-0.5)"]);
        check!("M593 T4\n", &["?Type (T) value out of range (0-3)"]);
        ensure!(cfg.get_input_shaping() == [x, y], "out of range values changed the shapers", cfg.get_input_shaping());
        check!("M593 X T1\n", &["ok"]);
        check!("M503\n", &["Input Shaping:", "M593 X F40.01 D0.15 T1", "M593 Y F55.5 D0.1 T2"]);
        check!("M502\n", &["ok"]);
        let [x, y] = cfg.get_input_shaping();
        ensure!(is(x, ShaperKind::Zvd, 40.01, 0.15) && is(y, ShaperKind::Zvd, 40.01, 0.15), "M502 did not reset the shapers", (x, y));

        // The same square, shaped (the defaults) and not
        #[cfg(feature = "with-ps-on")]
        let _ = serial_until("M80\n", "ok", Duration::from_secs(5)).await;
        let out = serial_until("G28\n", "ok", Duration::from_secs(30)).await;
        ensure!(out.lines().any(|l| l.starts_with("ok")), "G28 failed", out);
        check!("G90\n", &["ok"]);
        let out = serial_oks("G1 X20 Y20 F6000\nM400\n", 2, Duration::from_secs(20)).await;
        ensure!(out.lines().filter(|l| l.starts_with("ok")).count() == 2, "move to the start", out);
        let spm = cfg.get_steps_per_space_unit_as_vector();
        let spm_x = spm.get_coord(hwa::CoordSel::X).map_or(0.0, |v| v.to_f64());
        let spm_y = spm.get_coord(hwa::CoordSel::Y).map_or(0.0, |v| v.to_f64());
        let xy = || {
            let p = status.get_current_position().space_pos;
            [hwa::CoordSel::X, hwa::CoordSel::Y].map(|c| p.get_coord(c).map_or(f64::NAN, |v| v.to_f64()))
        };
        let mut paths: alloc::vec::Vec<alloc::vec::Vec<step_trace::Steps>> = alloc::vec::Vec::new();
        for shaping in [true, false] {
            if !shaping {
                check!("M593 F0\n", &["ok"]);
            }
            let origin = step_trace::start();
            let out = serial_oks("G1 X60 F12000\nG1 Y60\nG1 X20\nG1 Y20\nM400\n", 5, Duration::from_secs(30)).await;
            let path = step_trace::stop();
            ensure!(out.lines().filter(|l| l.starts_with("ok")).count() == 5, "the square did not complete", out);
            let end = step_trace::current();
            ensure!(end == origin, "not back on the same steps (shaping, end, origin)", (shaping, end, origin));
            let [px, py] = xy();
            ensure!((px - 20.0).abs() < 1e-3 && (py - 20.0).abs() < 1e-3, "the position is not the one of the steps", (shaping, px, py));
            paths.push(path);
        }
        // Positions strictly inside the square (both axes away from its sides): the cut corners
        let inside = |path: &[step_trace::Steps], origin: step_trace::Steps| {
            let side = |v: i64, o: i64, spm: f64| {
                let low = o;
                let high = o + (40.0 * spm).round() as i64;
                v != low && v != high
            };
            path.iter().filter(|p| side(p[0], origin[0], spm_x) && side(p[1], origin[1], spm_y)).count()
        };
        let origin = step_trace::current();
        let (shaped, unshaped) = (inside(&paths[0], origin), inside(&paths[1], origin));
        hwa::info!("{}: positions inside the square: shaped {}, unshaped {}", test_name, shaped, unshaped);
        ensure!(unshaped == 0 && shaped > 0, "the shaped corners are not cut (inside the square: shaped, unshaped)", (shaped, unshaped));

        // M410 halfway through a shaped move: the motors stop where they are, behind the commanded
        // motion, and the position must be theirs
        check!("M502\n", &["ok"]);
        let (origin, start) = (step_trace::current(), xy());
        test_hooks::serial_port_1_capture_start();
        test_hooks::serial_port_1_input(b"G1 X150 F6000\n").await;
        Timer::after(Duration::from_millis(400)).await;
        expect_err("M410 stops the shaped move halfway");
        let out = serial_until("M410\n", "ok", Duration::from_secs(10)).await;
        ensure!(out.contains("ok"), "M410 failed", out);
        Timer::after(Duration::from_millis(300)).await;
        let moved = (step_trace::current()[0] - origin[0]) as f64 / spm_x;
        let [px, _] = xy();
        ensure!(moved > 1.0 && moved < 129.0, "M410 did not stop the move halfway", moved);
        ensure!((px - start[0] - moved).abs() < 1e-3, "the position is not the one of the steps after M410", (px - start[0], moved));
        end_test(test_name);
    }

    // Separator
    hwa::info!("##");

    // T40: the extruder steps add up to the extrusion of a run of moves, whatever each one is: its
    // rounding residue is carried from move to move (each move rounded alone, those of a fraction
    // of a step extruded nothing, and the chords of an arc ~30% more than programmed)
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-port-1",
        feature = "with-motion",
        feature = "with-e-axis",
        feature = "with-x-axis",
        feature = "with-y-axis"
    ))]
    {
        let test_name = "T40 [Extruder steps carried across the moves]";
        begin_test(test_name);
        use embassy_time::Duration;
        use hwa::controllers::step_trace;
        macro_rules! ensure {
            ($cond:expr, $what:expr, $out:expr) => {
                if !$cond {
                    hwa::error!("{}: {}: {:?}", test_name, $what, $out);
                    finish_task(Err(test_name));
                    return;
                }
            };
        }
        macro_rules! run {
            ($lines:expr, $n:expr) => {{
                let lines: &str = $lines;
                let out = serial_oks(lines, $n, Duration::from_secs(60)).await;
                ensure!(out.lines().filter(|l| l.starts_with("ok")).count() == $n, "not completed", (lines, out));
            }};
        }
        #[cfg(feature = "with-ps-on")]
        let _ = serial_until("M80\n", "ok", Duration::from_secs(5)).await;
        let out = serial_until("G28\n", "ok", Duration::from_secs(30)).await;
        ensure!(out.lines().any(|l| l.starts_with("ok")), "G28 failed", out);
        #[cfg(feature = "with-hot-end")]
        run!("M302 P1\n", 1);
        // E in filament lengths (volumetric extrusion is on by default)
        #[cfg(feature = "with-volumetric-extrusion")]
        run!("M200 S0\n", 1);
        run!("M83\nM221 S100\nG90\nG1 X20 Y20 F6000\nM400\n", 5);
        let spm_e = processor
            .motion_planner
            .motion_config()
            .get_steps_per_space_unit_as_vector()
            .get_coord(hwa::CoordSel::E)
            .map_or(0.0, |v| v.to_f64());
        let (e0, _) = step_trace::extruder();
        // 50 moves of 0.0011 mm of filament (0.44 steps at 400 steps/mm)
        let mut lines = alloc::string::String::new();
        for i in 1..=50 {
            lines.push_str(alloc::format!("G1 X{:.1} E0.0011 F3000\n", 20.0 + 0.2 * i as f64).as_str());
        }
        lines.push_str("M400\n");
        run!(lines.as_str(), 51);
        // Only the arc below adds to it
        #[cfg_attr(not(feature = "with-arcs"), allow(unused_mut))]
        let mut nominal = 50.0 * 0.0011 * spm_e;
        // An arc: chords of a few steps each
        #[cfg(feature = "with-arcs")]
        {
            run!("G2 X50 Y20 R10 E0.1234 F3000\nM400\n", 2);
            nominal += 0.1234 * spm_e;
        }
        let (e1, _) = step_trace::extruder();
        let steps = e1 - e0;
        hwa::info!("{}: {} extruder steps, nominal {:.2}", test_name, steps, nominal);
        // The extruder starts and ends within half a step of its nominal position (the residue
        // carried from the moves before, and the one left): less than a step apart. Each move
        // rounded alone, the 0.44 steps ones extruded nothing (22 steps short)
        ensure!((steps as f64 - nominal).abs() < 1.0, "the extruder steps are not the nominal ones (steps, nominal)", (steps, nominal));
        #[cfg(feature = "with-volumetric-extrusion")]
        run!("M200 S1\n", 1);
        #[cfg(feature = "with-hot-end")]
        run!("M302 P0\n", 1);
        end_test(test_name);
    }

    // Separator
    hwa::info!("##");

    // T41: motor current (M907, mA RMS, as Prusa's firmware): the run current of the axes given is
    // written to their Trinamic drivers right away (the current registers only), reported by M907
    // and M503, kept through a configuration of the drivers, reset by M502 (the simulator board
    // sets none: the drivers take the current of their VREF pin)
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-port-1",
        feature = "with-motion",
        feature = "with-trinamic",
        feature = "with-x-axis",
        feature = "with-y-axis",
        feature = "with-e-axis"
    ))]
    {
        let test_name = "T41 [Motor current (M907)]";
        begin_test(test_name);
        use hwa::CoordSel;
        use printhor_hwi_native::test_hooks;
        macro_rules! check {
            ($line:expr, $must:expr) => {
                expect_err_if($line, $must);
                if let Err(e) = serial_expect($line, $must).await {
                    hwa::error!("{}: {}", test_name, e.as_str());
                    finish_task(Err(test_name));
                    return;
                }
            };
        }
        macro_rules! ensure {
            ($cond:expr, $what:expr, $out:expr) => {
                if !$cond {
                    hwa::error!("{}: {}: {:?}", test_name, $what, $out);
                    finish_task(Err(test_name));
                    return;
                }
            };
        }
        check!("M502\n", &["ok"]);
        ensure!(test_hooks::trinamic_run_current(CoordSel::X).is_none(), "the X driver does not take the VREF current by default", test_hooks::trinamic_run_current(CoordSel::X));
        // Marlin's current scales with R_sense 0.11 Ω and a hold multiplier of 0.5
        check!("M907 X580 E430\n", &["ok"]);
        ensure!(test_hooks::trinamic_run_current(CoordSel::X) == Some((true, 17, 8)), "M907 X580", test_hooks::trinamic_run_current(CoordSel::X));
        ensure!(test_hooks::trinamic_run_current(CoordSel::E) == Some((true, 13, 6)), "M907 E430", test_hooks::trinamic_run_current(CoordSel::E));
        ensure!(test_hooks::trinamic_run_current(CoordSel::Y).is_none(), "an axis not given changed", test_hooks::trinamic_run_current(CoordSel::Y));
        check!("M907\n", &["echo:M907 E430 X580", "ok"]);
        check!("M503\n", &["M907 E430 X580"]);
        // The low sensitivity range above ~950 mA
        check!("M907 X1200 Y0\n", &["ok"]);
        ensure!(test_hooks::trinamic_run_current(CoordSel::X) == Some((false, 20, 10)), "M907 X1200", test_hooks::trinamic_run_current(CoordSel::X));
        ensure!(test_hooks::trinamic_run_current(CoordSel::Y).is_none(), "M907 Y0 was not ignored", test_hooks::trinamic_run_current(CoordSel::Y));
        // A configuration of the drivers (after a reset of one) keeps the current
        let configured = test_hooks::trinamic_resets_cleared(CoordSel::X);
        expect_err("a TMC driver reset is detected");
        test_hooks::trinamic_inject_reset(CoordSel::X);
        let deadline = embassy_time::Instant::now() + embassy_time::Duration::from_secs(10);
        while test_hooks::trinamic_resets_cleared(CoordSel::X) == configured && embassy_time::Instant::now() < deadline {
            embassy_time::Timer::after(embassy_time::Duration::from_millis(20)).await;
        }
        ensure!(test_hooks::trinamic_run_current(CoordSel::X) == Some((false, 20, 10)), "the current was lost by the configuration", test_hooks::trinamic_run_current(CoordSel::X));
        // M502: the defaults of the board (none)
        check!("M502\n", &["ok"]);
        ensure!(test_hooks::trinamic_run_current(CoordSel::X).is_none(), "M502 did not restore the VREF current", test_hooks::trinamic_run_current(CoordSel::X));
        end_test(test_name);
    }

    // Commands answered through the host serial port that no other scenario sends: the probe
    // servo (M280: set, report, wrong index or angle), the probe deploy and stow (M401/M402), the
    // MCU micro-benchmarks without the mcu-bench feature (M801), the S-curve jerk (M800 J), the
    // G10/G11 of a machine without the firmware retraction (nothing to do), the GRBL build
    // info ($I) and a bed heating without power (M190 after M81)
    #[cfg(all(test, feature = "native", feature = "with-serial-port-1", feature = "with-motion"))]
    {
        let test_name = "T43 [Probe servo, jerk and other host commands]";
        begin_test(test_name);
        macro_rules! check {
            ($line:expr, $must:expr) => {
                expect_err_if($line, $must);
                if let Err(e) = serial_expect($line, $must).await {
                    hwa::error!("{}: {}", test_name, e.as_str());
                    finish_task(Err(test_name));
                    return;
                }
            };
        }
        #[cfg(feature = "with-ps-on")]
        check!("M80\n", &["ok"]);
        #[cfg(feature = "with-probe")]
        {
            expect_err("M280 with a servo index other than 0, or an angle out of [0, 180]");
            check!("M280 P1 S90\n", &["M280: unknown servo index"]);
            check!("M280 S999\n", &["M280: S<angle> in [0, 180] required"]);
            check!("M280 S90\n", &["ok"]);
            // Without an angle: the PWM state of the servo
            check!("M280\n", &["echo: M280 P0 duty: ", " max: ", " pulse: "]);
            check!("M401\n", &["ok"]);
            check!("M402\n", &["ok"]);
        }
        #[cfg(not(feature = "mcu-bench"))]
        check!("M801\n", &["echo:M801: build with the mcu-bench feature"]);
        // M802: the thermistor of each heater, measured and modelled (the simulator reads near room
        // temperature: tens of kOhm on a 100 kOhm NTC), and what the ADC measured: the sample, its
        // voltage and the reference, which the simulated board measures (3300 mV)
        #[cfg(feature = "with-hot-end")]
        {
            match serial_expect(
                "M802\n",
                &["echo:M802 T R:", " C:", " R25:", " beta:", " pullup:", " adc:", " vadc:", " vref:3300"],
            )
            .await
            {
                Ok(out) => {
                    let line = out.lines().find(|l| l.starts_with("echo:M802 T")).unwrap_or("");
                    let value = |key: &str| {
                        line.split(key)
                            .nth(1)
                            .and_then(|v| v.split_whitespace().next())
                            .and_then(|v| v.parse::<f32>().ok())
                    };
                    let consistent = match (value(" R:"), value(" pullup:"), value(" adc:"), value(" vadc:")) {
                        (Some(r), Some(pull_up), Some(sample), Some(mv)) => {
                            r > 0.0
                                && r.is_finite()
                                && (r - pull_up * sample / (4095.0 - sample)).abs() <= r * 0.001
                                && (mv - sample * 3300.0 / 4095.0).abs() <= 1.0
                        }
                        _ => false,
                    };
                    if !consistent {
                        hwa::error!("{}: M802 resistance, sample and voltage disagree: {:?}", test_name, out.as_str());
                        finish_task(Err(test_name));
                        return;
                    }
                }
                Err(e) => {
                    hwa::error!("{}: {}", test_name, e.as_str());
                    finish_task(Err(test_name));
                    return;
                }
            }
        }
        // M800 J: the jerk of every motion axis; S0 and J alone report nothing
        {
            let cfg = processor.motion_planner.motion_config().clone();
            let jerk_before = cfg.get_max_jerk();
            check!("M800 J1234\n", &["ok"]);
            let jerk = cfg.get_max_jerk();
            let changed = hwa::CoordSel::motion_relevant_axis()
                .iter()
                .filter(|axis| jerk_before.get_coord(*axis).is_some())
                .all(|axis| jerk.get_coord(axis) == Some(Real::from_f32(1234.0)));
            if !changed {
                hwa::error!("{}: M800 J1234 did not set the jerk: {:?}", test_name, jerk);
                finish_task(Err(test_name));
                return;
            }
            cfg.set_max_jerk(jerk_before);
        }
        // M800 per axis (after J, which sets every motion axis), and M503 reports it as an
        // `M800` line, with the corner speed change as Marlin's classic jerk (`M205 X Y`)
        #[cfg(all(feature = "with-x-axis", feature = "with-y-axis", feature = "with-z-axis"))]
        {
            let cfg = processor.motion_planner.motion_config().clone();
            let jerk_before = cfg.get_max_jerk();
            let corner_before = cfg.get_corner_speed_change();
            check!("M800 J1000 X2345 Z3456\n", &["ok"]);
            let jerk = cfg.get_max_jerk();
            if jerk.x != Some(Real::from_f32(2345.0))
                || jerk.y != Some(Real::from_f32(1000.0))
                || jerk.z != Some(Real::from_f32(3456.0))
            {
                hwa::error!("{}: M800 J1000 X2345 Z3456 did not set the jerk: {:?}", test_name, jerk);
                finish_task(Err(test_name));
                return;
            }
            check!("M205 X6 Y6\n", &["ok"]);
            check!("M503\n", &["M205 X6.0 Y6.0\n", "M800 ", " X2345.0 Y1000.0 Z3456.0"]);
            cfg.set_max_jerk(jerk_before);
            cfg.set_corner_speed_change(corner_before);
        }
        #[cfg(not(feature = "with-firmware-retraction"))]
        {
            check!("G10\n", &["ok"]);
            check!("G11\n", &["ok"]);
        }
        #[cfg(feature = "grbl-compat")]
        check!("$I\n", &["[VER:1.1 ", "[MSG: Machine: "]);
        #[cfg(all(feature = "with-ps-on", feature = "with-hot-bed"))]
        {
            check!("M81\n", &["ok"]);
            expect_err("M190 without power");
            check!("M190 S50\n", &[ERR, "PowerRequired"]);
            check!("M80\n", &["ok"]);
        }
        end_test(test_name);
    }

    // Drivers that can not be configured (none answers, as a board without motor power): M502
    // reports it, the task reports which ones to every channel and keeps retrying, a run current
    // (M907) set meanwhile is taken by the next configuration, and the recovery is reported once
    // they answer again
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-port-1",
        feature = "with-motion",
        feature = "with-trinamic",
        feature = "with-x-axis",
        not(feature = "with-motion-anthropomorphic-kinematics")
    ))]
    {
        let test_name = "T41b [TMC drivers not configured, then recovered]";
        begin_test(test_name);
        use hwa::CoordSel;
        use printhor_hwi_native::test_hooks;
        macro_rules! ensure {
            ($cond:expr, $what:expr, $out:expr) => {
                if !$cond {
                    hwa::error!("{}: {}: {:?}", test_name, $what, $out);
                    test_hooks::trinamic_clear_injections();
                    finish_task(Err(test_name));
                    return;
                }
            };
        }
        let out = serial_exchange("M502\n").await;
        ensure!(event_bus.has_flags(EventFlags::TMC_OK).await, "the drivers are configured", out);
        // No driver answers: each one fails its 3 attempts (~1 s read timeout each), so the
        // configuration fails after ~12 s, past the wait of M502 (5 s)
        expect_err("no TMC driver answers: they are not configured (M502 fails, the task retries)");
        for axis in hwa::controllers::TrinamicController::axes().iter().copied() {
            test_hooks::trinamic_set_mute(axis, true);
        }
        let out = serial_until("M502\n", "TMC drivers not configured:", embassy_time::Duration::from_secs(30)).await;
        ensure!(out.contains("echo: M502 Trinamic init failed"), "M502 reports the failure", out);
        // Every driver, each by its axis name
        let reported = out
            .lines()
            .find_map(|l| l.strip_prefix("echo: TMC drivers not configured:"))
            .and_then(|l| l.strip_suffix(". Retrying"))
            .unwrap_or("");
        ensure!(
            hwa::controllers::TrinamicController::axes()
                .iter()
                .all(|axis| reported.split(' ').any(|name| name == axis.name()))
                && reported.split(' ').filter(|name| !name.is_empty()).count()
                    == hwa::controllers::TrinamicController::axes().len(),
            "every driver is reported not configured",
            out
        );
        ensure!(!event_bus.has_flags(EventFlags::TMC_OK).await, "TMC_OK stays cleared", out);
        // Unconfigured: M907 is accepted, the next configuration takes the current
        let out = serial_exchange("M907 X700\n").await;
        ensure!(
            out.lines().any(|l| l.starts_with("ok")) && !out.contains("not applied"),
            "M907 is taken by the next configuration",
            out
        );
        // M80 waits for the drivers (bounded, 5 s after the power-up delay): it fails while they
        // do not answer
        #[cfg(feature = "with-ps-on")]
        {
            let out = serial_exchange_timeout("M80\n", embassy_time::Duration::from_secs(15)).await;
            ensure!(out.contains("Error:TMC drivers not configured"), "M80 reports the drivers not configured", out);
        }
        // They answer again: configured by the next retry, which is reported
        test_hooks::serial_port_1_capture_start();
        test_hooks::trinamic_clear_injections();
        ensure!(
            wait_transition(&mut subscriber, EventFlags::TMC_OK, true, 30).await,
            "the drivers are configured once they answer",
            test_hooks::serial_port_1_captured()
        );
        let deadline = embassy_time::Instant::now() + embassy_time::Duration::from_secs(2);
        while !test_hooks::serial_port_1_captured().contains("echo: TMC drivers configured")
            && embassy_time::Instant::now() < deadline
        {
            embassy_time::Timer::after(embassy_time::Duration::from_millis(10)).await;
        }
        let out = test_hooks::serial_port_1_capture_stop();
        ensure!(out.contains("echo: TMC drivers configured"), "the recovery is reported", out);
        ensure!(
            test_hooks::trinamic_run_current(CoordSel::X).is_some(),
            "the configuration took the run current set meanwhile (M907 X700)",
            test_hooks::trinamic_run_current(CoordSel::X)
        );
        // The defaults of the board (no run current: the VREF pin)
        let out = serial_exchange("M502\n").await;
        ensure!(test_hooks::trinamic_run_current(CoordSel::X).is_none(), "M502 restores the VREF current", out);
        end_test(test_name);
    }

    // The commands that only need the step pins (the end-stops, the enable pins) answer while the
    // motion driver is held: the Trinamic task holds it during each configuration or check of the
    // drivers, up to 15 s while they do not answer (no motor power). M119 waited for it (~7 s on a
    // bare SKR Pico), and so did M84 and the emergency stop (M112, a heater fault)
    #[cfg(feature = "with-motion")]
    {
        let test_name = "T42 [M119, M84 and M112 while the motion driver is held]";
        begin_test(test_name);
        /// Far shorter than a TMC operation, far longer than these commands
        const BOUND: embassy_time::Duration = embassy_time::Duration::from_secs(2);
        macro_rules! bounded {
            ($value:expr, $what:expr) => {
                match embassy_time::with_timeout(
                    BOUND,
                    processor.execute(CommChannel::Internal, &processing::GCodeCmd::new(0, None, $value), true),
                )
                .await
                {
                    Ok(Ok(_)) => {}
                    Ok(Err(e)) => {
                        hwa::error!("{}: {} failed: {:?}", test_name, $what, e);
                        finish_task(Err(test_name));
                        return;
                    }
                    Err(_) => {
                        hwa::error!("{}: {} waited for the motion driver", test_name, $what);
                        finish_task(Err(test_name));
                        return;
                    }
                }
            };
        }
        // As the Trinamic task during a TMC operation
        let motion_driver = processor.motion_planner.motion_driver().clone();
        let held = motion_driver.lock().await;
        held.step_actuator().enable_steppers(hwa::CoordSel::all_axis());

        bounded!(processing::GCodeValue::M119, "M119");
        bounded!(processing::GCodeValue::M84, "M84");
        if !held.step_actuator().enabled_steppers().is_empty() {
            hwa::error!("{}: M84 left the steppers enabled", test_name);
            finish_task(Err(test_name));
            return;
        }
        held.step_actuator().enable_steppers(hwa::CoordSel::all_axis());
        expect_err("M112 halts the machine (emergency stop)");
        bounded!(processing::GCodeValue::M112, "M112");
        let halted = processor.event_bus.has_flags(EventFlags::SYS_ALARM).await;
        let disabled = held.step_actuator().enabled_steppers().is_empty();
        drop(held);
        if !halted || !disabled {
            hwa::error!("{}: M112 halted: {} steppers disabled: {}", test_name, halted, disabled);
            finish_task(Err(test_name));
            return;
        }
        bounded!(processing::GCodeValue::M999, "M999");
        // Virtual homing, as after the other emergency stops (the position is lost)
        {
            let status = processor.motion_planner.motion_status().clone();
            let pos = hwa::controllers::Position::new_with_world_projection(
                &hwa::Contract::DEFAULT_WORLD_ORIGIN_WU,
            );
            status.update_last_planned_position(0, &pos);
            status.update_current_position(0, &pos);
        }
        end_test(test_name);
    }

    // Separator
    hwa::info!("##");

    // T44: no drift along a print job. A calibration cube (perimeters, arcs, diagonal infill of
    // short segments, retractions and z-hops), with input shaping and pressure advance when built:
    // after every layer the head goes back to the same point and the motors are at the same steps
    // (the position is the anchor plus the whole steps executed, see `motion::MotorPosition`: a
    // rounding error per segment would add up along the job), and M114 reports that point
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-port-1",
        feature = "with-motion",
        feature = "with-e-axis",
        feature = "with-x-axis",
        feature = "with-y-axis",
        feature = "with-z-axis",
        not(feature = "with-motion-delta-kinematics"),
        not(feature = "with-motion-anthropomorphic-kinematics")
    ))]
    {
        let test_name = "T44 [No drift along a print job]";
        begin_test(test_name);
        use alloc::string::String;
        use embassy_time::Duration;
        use hwa::controllers::step_trace;
        use printhor_hwi_native::simulation;
        macro_rules! ensure {
            ($cond:expr, $what:expr, $out:expr) => {
                if !$cond {
                    hwa::error!("{}: {}: {:?}", test_name, $what, $out);
                    finish_task(Err(test_name));
                    return;
                }
            };
        }
        macro_rules! run {
            ($lines:expr) => {{
                let lines: &str = $lines;
                let n = lines.lines().count();
                let out = serial_oks(lines, n, Duration::from_secs(300)).await;
                ensure!(out.lines().filter(|l| l.starts_with("ok")).count() == n, "not completed", (lines.len(), out));
            }};
        }
        // The logical X, Y of M114
        fn logical_xy(out: &str) -> Option<(f64, f64)> {
            let value = |axis: &str| {
                out.split_whitespace()
                    .find_map(|w| w.strip_prefix(axis))
                    .and_then(|v| v.parse::<f64>().ok())
            };
            Some((value("X:")?, value("Y:")?))
        }
        #[cfg(feature = "with-ps-on")]
        let _ = serial_until("M80\n", "ok", Duration::from_secs(5)).await;
        let out = serial_until("G28\n", "ok", Duration::from_secs(30)).await;
        ensure!(out.lines().any(|l| l.starts_with("ok")), "G28 failed", out);
        #[cfg(feature = "with-hot-end")]
        run!("M302 P1\n");
        // E in filament lengths (volumetric extrusion is on by default)
        #[cfg(feature = "with-volumetric-extrusion")]
        run!("M200 S0\n");
        run!("M83\nM221 S100\nG90\n");
        #[cfg(feature = "with-pressure-advance")]
        run!("M900 K0.05\n");
        // The reference point, away from the cube
        const REF: &str = "G1 X30.0 Y30.0 F12000\nM400\n";
        run!(REF);
        let head0 = simulation::head_position();
        let trace0 = step_trace::current();
        let m114 = serial_until("M114\n", "ok", Duration::from_secs(5)).await;
        ensure!(logical_xy(&m114).is_some_and(|(x, y)| (x - 30.0).abs() < 1e-3 && (y - 30.0).abs() < 1e-3), "M114 at the reference", m114);
        let (x0, y0, side, line_w) = (50.0f64, 50.0f64, 20.0f64, 0.4f64);
        // A few layers: each one about 25 s of simulated motion (25 layers checked by hand)
        let layers = 3;
        let mut worst = [0i64; 2];
        let mut size_err = [0i64; 2];
        let spm = {
            let v = processor.motion_planner.motion_config().get_steps_per_space_unit_as_vector();
            [v.x.map_or(0.0, |v| v.to_f64()), v.y.map_or(0.0, |v| v.to_f64())]
        };
        for layer in 0..layers {
            let z = 0.2 * (layer + 1) as f64;
            let mut g = String::new();
            g.push_str(alloc::format!("G1 Z{:.2} F600\n", z + 0.4).as_str());
            g.push_str(alloc::format!("G1 X{:.3} Y{:.3} F12000\n", x0, y0).as_str());
            g.push_str(alloc::format!("G1 Z{:.2} F600\nG1 E0.8 F2400\nM400\n", z).as_str());
            run!(g.as_str());
            // The perimeters, recorded: the extent of the outer one is the size of the cube
            g.clear();
            step_trace::start();
            // Three perimeters, outside in; the inner one with rounded corners (arcs) when built
            for p in 0..3 {
                let o = p as f64 * line_w;
                let (a, b) = (x0 + o, x0 + side - o);
                let (c, d) = (y0 + o, y0 + side - o);
                let e = (side - 2.0 * o) * 0.0333;
                #[cfg(feature = "with-arcs")]
                if p == 2 {
                    let r = 2.0;
                    g.push_str(alloc::format!("G1 X{:.3} Y{:.3} F3000\n", a, c + r).as_str());
                    g.push_str(alloc::format!("G1 X{:.3} Y{:.3} E{:.5}\n", a, d - r, e).as_str());
                    g.push_str(alloc::format!("G2 X{:.3} Y{:.3} I{:.3} J0 E0.1\n", a + r, d, r).as_str());
                    g.push_str(alloc::format!("G1 X{:.3} Y{:.3} E{:.5}\n", b - r, d, e).as_str());
                    g.push_str(alloc::format!("G2 X{:.3} Y{:.3} I0 J{:.3} E0.1\n", b, d - r, -r).as_str());
                    g.push_str(alloc::format!("G1 X{:.3} Y{:.3} E{:.5}\n", b, c + r, e).as_str());
                    g.push_str(alloc::format!("G2 X{:.3} Y{:.3} I{:.3} J0 E0.1\n", b - r, c, -r).as_str());
                    g.push_str(alloc::format!("G1 X{:.3} Y{:.3} E{:.5}\n", a + r, c, e).as_str());
                    g.push_str(alloc::format!("G2 X{:.3} Y{:.3} I0 J{:.3} E0.1\n", a, c + r, r).as_str());
                    continue;
                }
                g.push_str(alloc::format!("G1 X{:.3} Y{:.3} F3000\n", a, c).as_str());
                g.push_str(alloc::format!("G1 X{:.3} Y{:.3} E{:.5}\n", a, d, e).as_str());
                g.push_str(alloc::format!("G1 X{:.3} Y{:.3} E{:.5}\n", b, d, e).as_str());
                g.push_str(alloc::format!("G1 X{:.3} Y{:.3} E{:.5}\n", b, c, e).as_str());
                g.push_str(alloc::format!("G1 X{:.3} Y{:.3} E{:.5}\n", a, c, e).as_str());
            }
            g.push_str("M400\n");
            run!(g.as_str());
            let path = step_trace::stop();
            g.clear();
            // The trace has the steps of the motors. The size of the cube is measured on the head:
            // on Core-XY the motors are A = X + Y and B = X - Y, so the head is doubled there
            // (2X = A + B, 2Y = A - B, see `simulation::head_position`)
            #[cfg(feature = "with-motion-core-xy-kinematics")]
            let (path, scale) = (
                path.iter().map(|p| [p[0] + p[1], p[0] - p[1], p[2]]).collect::<std::vec::Vec<_>>(),
                2,
            );
            #[cfg(not(feature = "with-motion-core-xy-kinematics"))]
            let scale = 1;
            let extent = |i: usize| {
                let (lo, hi) = path.iter().fold((i64::MAX, i64::MIN), |(lo, hi), p| (lo.min(p[i]), hi.max(p[i])));
                (hi - lo) / scale
            };
            let size = [extent(0), extent(1)];
            let nominal = [(side * spm[0]).round() as i64, (side * spm[1]).round() as i64];
            if size != nominal {
                hwa::info!("{}: layer {}: cube size {:?} steps, nominal {:?}", test_name, layer, size, nominal);
            }
            size_err = [size_err[0].max((size[0] - nominal[0]).abs()), size_err[1].max((size[1] - nominal[1]).abs())];
            // Diagonal infill (45° one layer, 135° the next): short zig-zag segments
            let (lo, hi) = (x0 + 1.2 + line_w / 2.0, x0 + side - 1.2 - line_w / 2.0);
            let span = hi - lo;
            let step = 0.45f64;
            let n = (2.0 * span / step) as usize;
            g.push_str(alloc::format!("G1 X{:.3} Y{:.3} F6000\n", lo, lo).as_str());
            for k in 1..=n {
                let t = k as f64 * step;
                // Along the diagonal of the inner square, alternating sides
                let (u, v) = if t <= span { (t, 0.0) } else { (span, t - span) };
                let (px, py) = if k % 2 == 1 { (lo + u, lo + v) } else { (lo + v, lo + u) };
                let (px, py) = if layer % 2 == 1 { (x0 + side - (px - x0), py) } else { (px, py) };
                g.push_str(alloc::format!("G1 X{:.3} Y{:.3} E0.01500\n", px, py).as_str());
            }
            g.push_str("G1 E-0.8 F2400\n");
            g.push_str(REF);
            run!(g.as_str());
            let head = simulation::head_position();
            let d = [head[0] - head0[0], head[1] - head0[1]];
            worst = [worst[0].max(d[0].abs()), worst[1].max(d[1].abs())];
            hwa::info!("{}: layer {} Z{:.2}: X/Y steps from the reference {:?}", test_name, layer, z, d);
        }
        let head = simulation::head_position();
        let trace = step_trace::current();
        let m114 = serial_until("M114\n", "ok", Duration::from_secs(5)).await;
        hwa::info!("{}: worst X/Y drift {:?} steps, worst cube size error {:?} steps ({:?} per mm); M114 {}", test_name, worst, size_err, spm, m114.lines().next().unwrap_or(""));
        ensure!(size_err == [0, 0], "the cube is not of its size (worst X/Y error, steps)", size_err);
        ensure!(worst == [0, 0], "the head did not come back to the same steps (worst X/Y)", worst);
        // The simulated motors follow the commanded steps (none lost)
        let lost: [i64; 3] = core::array::from_fn(|i| (head[i] - trace[i]) - (head0[i] - trace0[i]));
        ensure!(lost[0] == 0 && lost[1] == 0, "steps commanded and executed apart", lost);
        ensure!(logical_xy(&m114).is_some_and(|(x, y)| (x - 30.0).abs() < 1e-3 && (y - 30.0).abs() < 1e-3), "M114 at the reference", m114);
        #[cfg(feature = "with-hot-end")]
        run!("M302 P0\n");
        end_test(test_name);
    }

    // Separator
    hwa::info!("##");

    // T45: bed mesh leveling. A tilted bed in the simulator (the probe, the Z end-stop, touches it
    // under the head): G29 measures it, the moves follow it with the motors while the logical Z
    // stays (M114), the fade height, M420 S0, G30 with the mesh applied (the bed, not what is left),
    // and the persistence of the mesh (M500, M502, M501)
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-port-1",
        feature = "with-mesh-leveling",
        feature = "with-x-axis",
        feature = "with-y-axis",
        feature = "with-z-axis"
    ))]
    {
        let test_name = "T45 [Bed mesh leveling (G29, M420)]";
        begin_test(test_name);
        use embassy_time::Duration;
        use hwa::controllers::motion_control::bed_mesh::{POINTS_X, POINTS_Y};
        use printhor_hwi_native::simulation;
        let wait = Duration::from_secs(120);
        macro_rules! expect {
            ($line:expr, $needle:expr, $must:expr) => {{
                expect_err_if($line, &$must);
                let out = serial_until($line, $needle, wait).await;
                if !$must.iter().all(|m: &&str| out.contains(m)) {
                    hwa::error!("{}: {:?} answered: {:?}", test_name, $line, out);
                    simulation::configure_bed(None);
                    finish_task(Err(test_name));
                    return;
                }
                out
            }};
        }
        macro_rules! ensure {
            ($cond:expr, $what:expr, $out:expr) => {
                if !$cond {
                    hwa::error!("{}: {}: {:?}", test_name, $what, $out);
                    simulation::configure_bed(None);
                    finish_task(Err(test_name));
                    return;
                }
            };
        }
        fn word(out: &str, key: &str) -> Option<f64> {
            out.split_whitespace().find_map(|w| w.strip_prefix(key)).and_then(|v| v.parse::<f64>().ok())
        }
        // 0.5 mm up along the X travel (220 mm, 80 steps/mm), 0.25 mm along Y, 0.1 mm above the
        // end of the Z travel (400 steps/mm)
        fn tilted(x: i64, y: i64) -> i64 {
            40 + x * 200 / 17_600 + y * 100 / 17_600
        }
        let spm = processor.motion_planner.motion_config().get_steps_per_space_unit_as_vector();
        let z_spm = spm.z.map_or(400.0, |v| v.to_f64());
        simulation::configure_bed(Some(tilted));
        #[cfg(feature = "with-ps-on")]
        let _ = serial_until("M80\n", "ok", wait).await;
        // No mesh, whatever the EEPROM had (and the probe at the nozzle)
        expect!("M502\n", "ok", ["ok"]);
        expect!("M851 X0 Y0 Z0\n", "ok", ["ok"]);
        expect!("M206 Z0\n", "ok", ["ok"]);
        expect!("G28\n", "ok", ["ok"]);
        // The head parked after the homing (G28 answers before its park ends): where the steps of
        // a logical X, Y are
        expect!("M400\n", "ok", ["ok"]);
        let out = expect!("M114\n", "ok", ["X:"]);
        let head = simulation::head_position();
        let (Some(x0), Some(y0)) = (word(&out, "X:"), word(&out, "Y:")) else {
            ensure!(false, "M114 after G28", out);
            return;
        };
        let steps = |x: f64, y: f64| -> (i64, i64) {
            (
                head[0] + ((x - x0) * spm.x.map_or(80.0, |v| v.to_f64())).round() as i64,
                head[1] + ((y - y0) * spm.y.map_or(80.0, |v| v.to_f64())).round() as i64,
            )
        };
        // Where the probe (at the nozzle) homed Z: the safe homing point (the Z probe point, the
        // center of the travel by default), from the park at the end-stops
        let config = processor.motion_planner.motion_config();
        let (safe, parked) = (config.get_native_safe_homing_point(), config.get_native_endstop_position());
        let (Some(hx), Some(hy), Some(px), Some(py)) = (safe.x, safe.y, parked.x, parked.y) else {
            ensure!(false, "the safe homing point", (safe, parked));
            return;
        };
        let homed_at = steps(x0 + (hx - px).to_f64(), y0 + (hy - py).to_f64());
        // The height of the bed (mm) above the plane the homing found, at a logical X, Y
        let bed_mm = |x: f64, y: f64| -> f64 {
            let (sx, sy) = steps(x, y);
            (simulation::bed_height(sx, sy) - simulation::bed_height(homed_at.0, homed_at.1)) as f64 / z_spm
        };
        expect_err("M420 S1 without a mesh");
        expect!("M420 S1\n", "Fade Height", ["Bed leveling needs a mesh", "Bed Leveling OFF"]);
        // G29: every point probed and reported, then the mesh (applied)
        let _ = hwa::controllers::take_deployed_while_moving();
        let out = expect!("G29\n", "ok", ["Bilinear Leveling Grid:", "Bed Leveling ON"]);
        ensure!(out.matches("Bed X: ").count() == POINTS_X * POINTS_Y, "a report per point", out);
        // The probe is deployed at each point once the head stands still, never along the travel
        ensure!(!hwa::controllers::take_deployed_while_moving(), "the probe deployed while moving", out);
        let area = out.lines().find_map(|l| l.strip_prefix("echo:Mesh X:")).unwrap_or_default();
        let bounds: alloc::vec::Vec<f64> = area
            .split(|c: char| c == ' ' || c == ':' || c == 'Y')
            .flat_map(|w| w.split(".."))
            .filter_map(|v| v.parse::<f64>().ok())
            .collect();
        ensure!(bounds.len() == 4, "the probed area", out);
        let (lo, hi) = ([bounds[0], bounds[2]], [bounds[1], bounds[3]]);
        let rows: alloc::vec::Vec<alloc::vec::Vec<f64>> = out
            .lines()
            .skip_while(|l| !l.starts_with("Bilinear Leveling Grid:"))
            .skip(2)
            .take(POINTS_Y)
            .map(|l| l.split_whitespace().skip(1).filter_map(|v| v.parse::<f64>().ok()).collect())
            .collect();
        ensure!(rows.len() == POINTS_Y && rows.iter().all(|r| r.len() == POINTS_X), "the grid", out);
        for (j, row) in rows.iter().enumerate() {
            for (i, z) in row.iter().enumerate() {
                let x = lo[0] + (hi[0] - lo[0]) * i as f64 / (POINTS_X - 1) as f64;
                let y = lo[1] + (hi[1] - lo[1]) * j as f64 / (POINTS_Y - 1) as f64;
                ensure!((z - bed_mm(x, y)).abs() < 0.01, alloc::format!("height at X{x} Y{y}: {z} vs {}", bed_mm(x, y)), out);
            }
        }
        // The moves follow the bed: the nozzle at the logical Z above it wherever it is, with the
        // share of the correction of the fade height (`fade`, 0: none)
        let plane = simulation::bed_height(homed_at.0, homed_at.1);
        let at_z = |z: f64, fade: f64| -> i64 {
            let h = simulation::head_position();
            let bed = (simulation::bed_height(h[0], h[1]) - plane) as f64;
            let share = if fade > 0.0 { (1.0 - z / fade).max(0.0) } else { 1.0 };
            plane + (z * z_spm + bed * share).round() as i64
        };
        // The default fade height (10 mm): 97% of the correction at Z0.3
        for (x, y) in [(lo[0], lo[1]), (hi[0], lo[1] + 15.0), (lo[0] + 40.0, hi[1]), (hi[0] - 5.0, hi[1] - 5.0)] {
            let line = alloc::format!("G1 X{x:.2} Y{y:.2} Z0.3 F6000\n");
            expect!(line.as_str(), "ok", ["ok"]);
            expect!("M400\n", "ok", ["ok"]);
            let h = simulation::head_position();
            ensure!((h[2] - at_z(0.3, 10.0)).abs() <= 3, alloc::format!("Z0.3 at X{x} Y{y}: head {:?}, expected {}", h, at_z(0.3, 10.0)), h);
            let out = expect!("M114\n", "ok", ["X:"]);
            ensure!(word(&out, "Z:").is_some_and(|z| (z - 0.3).abs() < 0.005), "M114 reports the logical Z", out);
        }
        // The fade: half the correction at half the fade height, none above it
        expect!("M420 Z1\n", "Fade Height", ["Fade Height 1.00"]);
        let (x, y) = (hi[0] - 5.0, hi[1] - 5.0);
        let correction = |share: f64| (bed_mm(x, y) * share * z_spm).round() as i64;
        expect!("G1 Z0.5 F600\n", "ok", ["ok"]);
        expect!("M400\n", "ok", ["ok"]);
        let h = simulation::head_position();
        ensure!((h[2] - (plane + 200 + correction(0.5))).abs() <= 3, "half the correction at Z0.5 (fade 1)", h);
        expect!("G1 Z1.5 F600\n", "ok", ["ok"]);
        expect!("M400\n", "ok", ["ok"]);
        let h = simulation::head_position();
        ensure!((h[2] - (plane + 600)).abs() <= 3, "no correction above the fade height", h);
        expect!("M420 Z0\n", "ok", ["Fade Height 0.00"]);
        expect!("G1 Z0.3 F600\n", "ok", ["ok"]);
        expect!("M400\n", "ok", ["ok"]);
        // Not applied (M420 S0): the motors as the plane of the homing, the logical Z the same
        expect!("M420 S0\n", "Fade Height", ["Bed Leveling OFF"]);
        let h = simulation::head_position();
        ensure!((h[2] - at_z(0.3, 0.0)).abs() <= 3, "M420 S0 does not move the motors", h);
        let out = expect!("M114\n", "ok", ["X:"]);
        ensure!(word(&out, "Z:").is_some_and(|z| (z - 0.3 - bed_mm(x, y)).abs() < 0.01), "the logical Z without the mesh", out);
        expect!("G1 Z0.3 F600\n", "ok", ["ok"]);
        expect!("M400\n", "ok", ["ok"]);
        let h = simulation::head_position();
        ensure!((h[2] - (plane + 120)).abs() <= 3, "Z0.3 over the plane of the homing without the mesh", h);
        // Kept by M500, gone with M502, back with M501 (not applied: as stored)
        expect!("M500\n", "ok", ["ok"]);
        expect!("M502\n", "ok", ["ok"]);
        expect!("M420 V\n", "Fade Height", ["No mesh", "Bed Leveling OFF"]);
        expect!("M501\n", "ok", ["ok"]);
        expect!("M420 V\n", "Fade Height", ["Bed Leveling OFF", "Bilinear Leveling Grid:"]);
        expect!("M420 S1 Z10\n", "Fade Height", ["Bed Leveling ON", "Fade Height 10.00"]);
        expect!("M503\n", "ok", ["M420 S1 Z10.0"]);
        // G30 with the mesh applied reports the bed, not what is left after the leveling
        let (px, py) = (lo[0] + 25.0, lo[1] + 30.0);
        let line = alloc::format!("G30 X{px:.2} Y{py:.2}\n");
        let out = expect!(line.as_str(), "ok", ["Bed X: "]);
        // `Bed X: <x> Y: <y> Z: <z>`
        let probed = out.split("Z: ").nth(1).and_then(|r| r.split_whitespace().next()).and_then(|v| v.parse::<f64>().ok());
        ensure!(probed.is_some_and(|z| (z - bed_mm(px, py)).abs() < 0.01), "G30 over the tilted bed", out);
        expect!("M420 V\n", "Fade Height", ["Bed Leveling ON"]);
        expect!("M420 S0\n", "Fade Height", ["Bed Leveling OFF"]);
        // A stop of the host (M410) while G29 runs: read at once (G29 keeps the control task), the
        // probing ends at the point it is at, G29 fails and leaves no mesh. Sent as the first point
        // is reported: the travel to the next one
        {
            use embassy_time::{Instant, Timer};
            use printhor_hwi_native::test_hooks;
            let deadline = Instant::now() + wait;
            test_hooks::serial_port_1_capture_start();
            test_hooks::serial_port_1_input(b"G29\n").await;
            while !test_hooks::serial_port_1_captured().contains("Bed X: ") && Instant::now() < deadline {
                Timer::after(Duration::from_millis(2)).await;
            }
            test_hooks::serial_port_1_input(b"M410\n").await;
            while test_hooks::serial_port_1_captured().lines().filter(|l| l.starts_with("ok")).count() < 2
                && Instant::now() < deadline
            {
                Timer::after(Duration::from_millis(5)).await;
            }
            Timer::after(RESPONSE_GRACE).await;
            let out = test_hooks::serial_port_1_capture_stop();
            ensure!(out.contains("probing aborted"), "M410 ends G29", out);
            ensure!(out.matches("Bed X: ").count() == 1, "G29 stops at the point it is at", out);
            ensure!(!out.contains("Bilinear Leveling Grid:"), "no mesh from a stopped G29", out);
        }
        expect!("M420 V\n", "Fade Height", ["No mesh", "Bed Leveling OFF"]);
        // M410 while the probe descends (G30): the descent stops there (it does not see the request,
        // already cleared, when its future is polled again: the count of stops), not probed, the
        // position lost
        {
            use embassy_time::{Instant, Timer};
            use printhor_hwi_native::test_hooks;
            let deadline = Instant::now() + wait;
            let z0 = simulation::head_position()[2];
            test_hooks::serial_port_1_capture_start();
            test_hooks::serial_port_1_input(b"G30\n").await;
            // Down (the nozzle is already the deploy clearance above the bed: no raise first)
            let mut top = z0;
            while Instant::now() < deadline {
                let z = simulation::head_position()[2];
                top = top.max(z);
                if z < top - 40 {
                    break;
                }
                Timer::after(Duration::from_millis(1)).await;
            }
            test_hooks::serial_port_1_input(b"M410\n").await;
            let stopped_at = simulation::head_position()[2];
            while test_hooks::serial_port_1_captured().lines().filter(|l| l.starts_with("ok")).count() < 2
                && Instant::now() < deadline
            {
                Timer::after(Duration::from_millis(5)).await;
            }
            Timer::after(RESPONSE_GRACE).await;
            let out = test_hooks::serial_port_1_capture_stop();
            ensure!(stopped_at < top - 40, "G30 descended", (z0, top, stopped_at));
            ensure!(out.contains("probing aborted. Homing (G28) is required"), "M410 ends the descent of G30", out);
            ensure!(!out.contains("Bed X: "), "not probed after the stop", out);
            let h = simulation::head_position();
            // 20 steps/ms in the simulator: a few ms to read the stop, far from the 10 mm (4000 steps)
            // left to the bed
            ensure!(h[2] >= stopped_at - 2000, alloc::format!("the descent stops: {} -> {}", stopped_at, h[2]), out);
        }
        expect!("G28\n", "ok", ["ok"]);
        // Its park ended before the next scenario resets the simulator
        expect!("M400\n", "ok", ["ok"]);
        simulation::configure_bed(None);
        end_test(test_name);
    }

    // Separator
    hwa::info!("##");

    // T45b: the bed mesh with the probe beside the nozzle, on either side (M851 X+33 Y-4 as a
    // P3Steel, X-30 Y-10 as a Sapphire Pro), on a tilted and twisted bed (0.4 mm up towards +X: a
    // mesh mirrored or shifted along X would leave tenths), through the steps of the leveling of
    // Printhor Studio: G28 (the probe over the Z probe point), the paper test there (the nozzle over
    // the point the probe touched), G29, then the nozzle at Z0 with the mesh applied, over the probe
    // point, the corners of the probed area and the tramming corners: the same gap to the bed under
    // the nozzle everywhere within the probed area
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-port-1",
        feature = "with-mesh-leveling",
        feature = "with-probe",
        feature = "with-x-axis",
        feature = "with-y-axis",
        feature = "with-z-axis"
    ))]
    {
        let test_name = "T45b [Bed mesh with a probe XY offset: the same gap at every corner]";
        begin_test(test_name);
        use embassy_time::Duration;
        use printhor_hwi_native::simulation;
        let wait = Duration::from_secs(120);
        macro_rules! expect {
            ($line:expr, $needle:expr, $must:expr) => {{
                expect_err_if($line, &$must);
                let out = serial_until($line, $needle, wait).await;
                if !$must.iter().all(|m: &&str| out.contains(m)) {
                    hwa::error!("{}: {:?} answered: {:?}", test_name, $line, out);
                    simulation::configure_bed(None);
                    finish_task(Err(test_name));
                    return;
                }
                out
            }};
        }
        macro_rules! ensure {
            ($cond:expr, $what:expr, $out:expr) => {
                if !$cond {
                    hwa::error!("{}: {}: {:?}", test_name, $what, $out);
                    simulation::configure_bed(None);
                    finish_task(Err(test_name));
                    return;
                }
            };
        }
        fn word(out: &str, key: &str) -> Option<f64> {
            out.split_whitespace().find_map(|w| w.strip_prefix(key)).and_then(|v| v.parse::<f64>().ok())
        }
        // The probe beside the nozzle (head steps, 80 steps/mm): set for each case
        use core::sync::atomic::{AtomicI64, Ordering};
        static OFFSET: [AtomicI64; 2] = [AtomicI64::new(0), AtomicI64::new(0)];
        // The bed under the nozzle (Z steps at head X, Y steps): 0.4 mm up along the X travel
        // (220 mm), 0.2 mm down along Y and a twist of 0.3 mm (the bed of the user: no plane)
        fn bed(x: i64, y: i64) -> i64 {
            40 + x * 160 / 17_600 - y * 80 / 17_600 + x * y * 120 / (17_600 * 17_600)
        }
        // What the probe (the Z end-stop) touches: the bed under the probe, beside the head
        fn under_probe(x: i64, y: i64) -> i64 {
            bed(x + OFFSET[0].load(Ordering::Relaxed), y + OFFSET[1].load(Ordering::Relaxed))
        }
        let spm = processor.motion_planner.motion_config().get_steps_per_space_unit_as_vector();
        let (x_spm, y_spm) = (spm.x.map_or(80.0, |v| v.to_f64()), spm.y.map_or(80.0, |v| v.to_f64()));
        let z_spm = spm.z.map_or(400.0, |v| v.to_f64());
        for steps_offset in [[2640i64, -320i64], [-2400, -800]] {
            OFFSET[0].store(steps_offset[0], Ordering::Relaxed);
            OFFSET[1].store(steps_offset[1], Ordering::Relaxed);
            let offset_mm = [steps_offset[0] as f64 / x_spm, steps_offset[1] as f64 / y_spm];
            hwa::info!("{}: the probe at X{} Y{} of the nozzle", test_name, offset_mm[0], offset_mm[1]);
            simulation::configure_bed(Some(under_probe));
            #[cfg(feature = "with-ps-on")]
            let _ = serial_until("M80\n", "ok", wait).await;
            expect!("M502\n", "ok", ["ok"]);
            let line = alloc::format!("M851 X{:.3} Y{:.3} Z0\n", offset_mm[0], offset_mm[1]);
            expect!(line.as_str(), "ok", ["ok"]);
            expect!("M206 Z0\n", "ok", ["ok"]);
            expect!("G28\n", "ok", ["ok"]);
            // The nozzle parked after the homing (G28 answers before its park ends)
            expect!("M400\n", "ok", ["ok"]);
            let out = expect!("M114\n", "ok", ["X:"]);
            let head = simulation::head_position();
            let (Some(x0), Some(y0)) = (word(&out, "X:"), word(&out, "Y:")) else {
                ensure!(false, "M114 after G28", out);
                return;
            };
            let steps = |x: f64, y: f64| -> (i64, i64) {
                (head[0] + ((x - x0) * x_spm).round() as i64, head[1] + ((y - y0) * y_spm).round() as i64)
            };
            // Where the probe touched the bed in the homing (the Z probe point): the nozzle at the safe
            // homing point, the probe beside it. G28 parks X and Y at the end-stops (the start of the
            // travel): the logical X, Y there are known
            let config = processor.motion_planner.motion_config();
            let (safe, parked) = (config.get_native_safe_homing_point(), config.get_native_endstop_position());
            let (Some(sx), Some(sy), Some(px), Some(py)) = (safe.x, safe.y, parked.x, parked.y) else {
                ensure!(false, "the safe homing point", (safe, parked));
                return;
            };
            let probe_point = [
                x0 + (sx - px).to_f64() + offset_mm[0],
                y0 + (sy - py).to_f64() + offset_mm[1],
            ];
            // The gap between the nozzle and the bed under it (Z steps), the nozzle at Z0 at X, Y
            macro_rules! gap_at {
                ($x:expr, $y:expr) => {{
                    let line = alloc::format!("G1 Z2 F600\nG1 X{:.3} Y{:.3} F6000\nG1 Z0 F600\n", $x, $y);
                    for l in line.lines() {
                        let l = alloc::format!("{l}\n");
                        expect!(l.as_str(), "ok", ["ok"]);
                    }
                    expect!("M400\n", "ok", ["ok"]);
                    let h = simulation::head_position();
                    let (sx, sy) = steps($x, $y);
                    ensure!((h[0] - sx).abs() <= 1 && (h[1] - sy).abs() <= 1, alloc::format!("the nozzle at X{} Y{}: head {:?}, expected {:?} (parked at X{x0} Y{y0}, {:?})", $x, $y, h, (sx, sy), head), h);
                    h[2] - bed(h[0], h[1])
                }};
            }
            // The paper test: the nozzle over the point the probe touched, Z0 at the bed (M851 Z0)
            expect!("M420 S0\n", "Fade Height", ["Bed Leveling OFF"]);
            let gap = gap_at!(probe_point[0], probe_point[1]);
            ensure!(gap.abs() <= 2, alloc::format!("the paper test: Z0 over the probe point, {gap} steps off"), probe_point);
            // The mesh, at the probe XY
            let out = expect!("G29\n", "ok", ["Bilinear Leveling Grid:", "Bed Leveling ON"]);
            let area = out.lines().find_map(|l| l.strip_prefix("echo:Mesh X:")).unwrap_or_default();
            let bounds: alloc::vec::Vec<f64> = area
                .split(|c: char| c == ' ' || c == ':' || c == 'Y')
                .flat_map(|w| w.split(".."))
                .filter_map(|v| v.parse::<f64>().ok())
                .collect();
            ensure!(bounds.len() == 4, "the probed area", out);
            let (lo, hi) = ([bounds[0], bounds[2]], [bounds[1], bounds[3]]);
            // With the mesh applied (the fade height: the whole correction at Z0), the nozzle at Z0
            // touches the bed alike everywhere: the probe point, the corners of the probed area, the
            // tramming corners of Printhor Studio (30 mm inside the bed) when within it, points between
            let mut points: alloc::vec::Vec<[f64; 2]> = alloc::vec![
                probe_point,
                [lo[0], lo[1]],
                [hi[0], lo[1]],
                [hi[0], hi[1]],
                [lo[0], hi[1]],
                [lo[0] + (hi[0] - lo[0]) * 0.3, lo[1] + (hi[1] - lo[1]) * 0.8],
                [lo[0] + (hi[0] - lo[0]) * 0.9, lo[1] + (hi[1] - lo[1]) * 0.15],
            ];
            points.extend([[30.0, 30.0], [190.0, 30.0], [190.0, 190.0], [30.0, 190.0]]);
            // Outside the probed area the mesh holds the height of its edge (the probe point of
            // the native build, the frame origin, may be): not where it must match
            points.retain(|c| (lo[0] - 1e-6..=hi[0] + 1e-6).contains(&c[0]) && (lo[1] - 1e-6..=hi[1] + 1e-6).contains(&c[1]));
            ensure!(points.len() >= 6, "points within the probed area", (points.len(), lo, hi));
            for p in points.iter() {
                let gap = gap_at!(p[0], p[1]);
                ensure!(gap.abs() <= 3, alloc::format!("Z0 with the mesh at X{} Y{}: {gap} steps ({} mm) off the bed", p[0], p[1], gap as f64 / z_spm), (lo, hi));
                let out = expect!("M114\n", "ok", ["X:"]);
                ensure!(word(&out, "Z:").is_some_and(|z| z.abs() < 0.005), "M114 reports Z0", out);
            }
            // G30 at a corner (the probe there): the bed above the plane of the homing
            let line = alloc::format!("G30 X{:.2} Y{:.2}\n", hi[0], lo[1]);
            let out = expect!(line.as_str(), "ok", ["Bed X: "]);
            let (sx, sy) = steps(hi[0], lo[1]);
            let (px, py) = steps(probe_point[0], probe_point[1]);
            let expected = (bed(sx, sy) - bed(px, py)) as f64 / z_spm;
            let probed = out.split("Z: ").nth(1).and_then(|r| r.split_whitespace().next()).and_then(|v| v.parse::<f64>().ok());
            ensure!(probed.is_some_and(|z| (z - expected).abs() < 0.01), alloc::format!("G30 at a corner: {expected} expected"), out);
            expect!("M420 S0\n", "Fade Height", ["Bed Leveling OFF"]);
        }
        expect!("M502\n", "ok", ["ok"]);
        simulation::configure_bed(None);
        expect!("G28\n", "ok", ["ok"]);
        // Its park ended before the next scenario resets the simulator
        expect!("M400\n", "ok", ["ok"]);
        end_test(test_name);
    }

    // Separator
    hwa::info!("##");

    // T46: the heated chamber. Its target (M141), the wait for it (M191, with the simulated thermal
    // model), the report (M105 `C:`), its PID (M309, M503, M500/M502/M501) and its autotune id
    #[cfg(all(test, feature = "native", feature = "with-serial-port-1", feature = "with-chamber"))]
    {
        let test_name = "T46 [Heated chamber (M141, M191, M309)]";
        begin_test(test_name);
        use embassy_time::{Duration, Instant};
        use printhor_hwi_native::simulation::{self, Heater, ThermalProfile};
        let wait = Duration::from_secs(60);
        macro_rules! expect {
            ($line:expr, $needle:expr, $must:expr) => {{
                expect_err_if($line, &$must);
                let out = serial_until($line, $needle, wait).await;
                if !$must.iter().all(|m: &&str| out.contains(m)) {
                    hwa::error!("{}: {:?} answered: {:?}", test_name, $line, out);
                    simulation::configure_heater(Heater::Chamber, ThermalProfile::CHAMBER);
                    finish_task(Err(test_name));
                    return;
                }
                out
            }};
        }
        macro_rules! ensure {
            ($cond:expr, $what:expr, $out:expr) => {
                if !$cond {
                    hwa::error!("{}: {}: {:?}", test_name, $what, $out);
                    simulation::configure_heater(Heater::Chamber, ThermalProfile::CHAMBER);
                    finish_task(Err(test_name));
                    return;
                }
            };
        }
        // A small chamber, so that the test is short: 25ºC to 40ºC in about 8 s at full power
        simulation::configure_heater(
            Heater::Chamber,
            ThermalProfile { heating_rate_c_per_s: 2.0, cooling_coefficient: 0.02, sensor_lag_s: 0.0, ..ThermalProfile::CHAMBER },
        );
        #[cfg(feature = "with-ps-on")]
        let _ = serial_until("M80\n", "ok", wait).await;
        let out = expect!("M105\n", "ok", ["ok T:", " C:"]);
        // The ambient temperature within the quantization of the simulated ADC, no target
        let chamber = out
            .split(" C:")
            .nth(1)
            .and_then(|r| r.split_whitespace().next())
            .and_then(|v| v.parse::<f64>().ok());
        ensure!(
            chamber.is_some_and(|t| (t - 25.0).abs() < 0.5) && out.contains(" /0.00 C@:0.00"),
            "M105: the chamber at the ambient temperature, off",
            out
        );
        // Above its MAXTEMP (80ºC): rejected
        expect!("M141 S999\n", "\n", [ERR]);
        expect!("M141 S35\n", "ok", ["ok"]);
        ensure!(processor.chamber.lock().await.get_target_temp() == 35.0, "M141 S35 not applied", ());
        // M191 answers once the air reached the target
        let t0 = Instant::now();
        expect!("M191 S40\n", "ok", ["ok"]);
        let (elapsed, temp) = (t0.elapsed(), simulation::heater_temperature(Heater::Chamber));
        hwa::info!("{}: M191 S40 took {} ms, at {} ºC", test_name, elapsed.as_millis(), temp);
        ensure!(elapsed >= Duration::from_secs(2), "M191 did not wait for the chamber", elapsed.as_millis());
        ensure!((temp - 40.0).abs() <= 2.0, "M191 answered away from the target", temp);
        ensure!(simulation::heater_power(Heater::Chamber) > 0.0, "the chamber target is not held", ());
        let out = expect!("M105\n", "ok", [" C:"]);
        ensure!(out.contains(" /40.00 C@:"), "M105: the chamber target", out);
        expect!("M141 S0\n", "ok", ["ok"]);
        ensure!(simulation::heater_power(Heater::Chamber) == 0.0, "M141 S0 did not cut the chamber power", ());
        // Its PID: set, reported, stored, reset and restored
        let defaults = processor.chamber.lock().await.get_pid();
        expect!("M309 P10 I0.5 D100\n", "ok", ["ok"]);
        ensure!(processor.chamber.lock().await.get_pid() == (10.0, 0.5, 100.0), "M309 not applied", ());
        expect!("M503\n", "ok", ["M309 P10.0 I0.5 D100.0"]);
        expect!("M500\n", "ok", ["ok"]);
        expect!("M502\n", "ok", ["ok"]);
        ensure!(processor.chamber.lock().await.get_pid() == defaults, "M502 did not reset the chamber PID", ());
        expect!("M501\n", "ok", ["ok"]);
        ensure!(processor.chamber.lock().await.get_pid() == (10.0, 0.5, 100.0), "M501 did not restore the chamber PID", ());
        expect!("M502\n", "ok", ["ok"]);
        expect!("M500\n", "ok", ["ok"]);
        // The autotune of the chamber is heater -2 (as Marlin), within its MAXTEMP
        expect!("M303 E-2 S999\n", "\n", [ERR, "PID Autotune failed! Temperature too high"]);
        simulation::configure_heater(Heater::Chamber, ThermalProfile::CHAMBER);
        end_test(test_name);
    }

    // Separator
    hwa::info!("##");

    // T47: more than one extruder (`NUM_EXTRUDERS` > 1). `T<n>` sends the steps of E to the motor
    // of that extruder (once the queued moves end), M104/M109 heat its hot-end (`T`, or the active
    // one), M105 reports every hot-end, M301/M303 `E<n>` its PID and autotune, M500 stores them
    #[cfg(all(test, feature = "native", feature = "with-serial-port-1", feature = "with-hot-end", multi_extruder))]
    {
        let test_name = "T47 [Extruders (T<n>, M104/M109 T, M301 E)]";
        begin_test(test_name);
        use embassy_time::{Duration, Instant};
        use printhor_hwi_native::simulation::{self, Heater, ThermalProfile};
        let wait = Duration::from_secs(60);
        let restore = || {
            simulation::configure_heater(Heater::HotEnd1, ThermalProfile::HOT_END);
        };
        macro_rules! expect {
            ($line:expr, $needle:expr, $must:expr) => {{
                expect_err_if($line, &$must);
                let out = serial_until($line, $needle, wait).await;
                if !$must.iter().all(|m: &&str| out.contains(m)) {
                    hwa::error!("{}: {:?} answered: {:?}", test_name, $line, out);
                    restore();
                    finish_task(Err(test_name));
                    return;
                }
                out
            }};
        }
        macro_rules! ensure {
            ($cond:expr, $what:expr, $out:expr) => {
                if !$cond {
                    hwa::error!("{}: {}: {:?}", test_name, $what, $out);
                    restore();
                    finish_task(Err(test_name));
                    return;
                }
            };
        }
        let extra = |i: usize| &processor.extra_hot_ends[i - 1];
        // A light hot-end, so that the test is short: 25ºC to 60ºC in about 2 s at full power
        simulation::configure_heater(
            Heater::HotEnd1,
            ThermalProfile { heating_rate_c_per_s: 20.0, cooling_coefficient: 0.05, ..ThermalProfile::HOT_END },
        );
        #[cfg(feature = "with-ps-on")]
        let _ = serial_until("M80\n", "ok", wait).await;
        expect!("G28\n", "ok", ["ok"]);
        // The steps of E go to the motor of the active extruder only
        expect!("M302 P1\n", "ok", ["ok"]);
        expect!("M83\n", "ok", ["ok"]);
        let e = || [simulation::extruder_position(0), simulation::extruder_position(1)];
        let before = e();
        expect!("G1 E2 F600\n", "ok", ["ok"]);
        expect!("M400\n", "ok", ["ok"]);
        let after = e();
        let e0_steps = after[0] - before[0];
        ensure!(e0_steps > 0 && after[1] == before[1], "G1 E2 with T0: only the motor of the first extruder", (before, after));
        expect!("T1\n", "ok", ["ok"]);
        expect!("G1 E2 F600\n", "ok", ["ok"]);
        expect!("M400\n", "ok", ["ok"]);
        let last = e();
        ensure!(last[0] == after[0] && last[1] - after[1] == e0_steps, "G1 E2 with T1: only the motor of the second extruder", (after, last));
        // Back: the retraction goes to the first one again
        expect!("T0\n", "ok", ["ok"]);
        expect!("G1 E-1 F600\n", "ok", ["ok"]);
        expect!("M400\n", "ok", ["ok"]);
        let back = e();
        ensure!(back[0] < last[0] && back[1] == last[1], "G1 E-1 with T0 again", (last, back));
        expect!("M302 P0\n", "ok", ["ok"]);
        // A tool the machine does not have: the one after the extruders is the laser/spindle (see
        // T48) when the machine has one
        let missing = alloc::format!("T{}\n", hwa::NUM_EXTRUDERS + usize::from(cfg!(laser_spindle_tool)));
        expect!(missing.as_str(), "\n", [ERR, "Invalid extruder"]);
        expect!("M104 T9 S100\n", "\n", [ERR, "Invalid extruder"]);
        // M104 T1: the hot-end of the second extruder only
        expect!("M104 T1 S60\n", "ok", ["ok"]);
        ensure!(extra(1).lock().await.get_target_temp() == 60.0, "M104 T1 S60 not applied", ());
        ensure!(processor.hot_end.lock().await.get_target_temp() == 0.0, "M104 T1 changed the first hot-end", ());
        let out = expect!("M105\n", "ok", [" T0:", " T1:", " @1:"]);
        ensure!(out.contains(" /60.00 @1:") && out.contains(" T:") , "M105: the target of T1", out);
        // M109 T1 waits for it
        let t0 = Instant::now();
        expect!("M109 T1 S60\n", "ok", ["ok"]);
        let temp = simulation::heater_temperature(Heater::HotEnd1);
        hwa::info!("{}: M109 T1 S60 took {} ms, at {} ºC", test_name, t0.elapsed().as_millis(), temp);
        ensure!((temp - 60.0).abs() <= 3.0, "M109 T1 answered away from the target", temp);
        ensure!(simulation::heater_power(Heater::HotEnd) == 0.0, "M109 T1 heated the first hot-end", ());
        // With T1 active, M104 without T heats it; T: reports it
        expect!("T1\n", "ok", ["ok"]);
        expect!("M104 S50\n", "ok", ["ok"]);
        ensure!(extra(1).lock().await.get_target_temp() == 50.0, "M104 without T: the active extruder", ());
        let out = expect!("M105\n", "ok", [" T:"]);
        ensure!(out.split(" T:").nth(1).is_some_and(|r| r.contains(" /50.00")), "M105 T: the active hot-end", out);
        expect!("M104 S0\n", "ok", ["ok"]);
        expect!("T0\n", "ok", ["ok"]);
        ensure!(simulation::heater_power(Heater::HotEnd1) == 0.0, "M104 S0 did not cut the power of T1", ());
        // Its PID: set, reported, stored, reset and restored
        let defaults = extra(1).lock().await.get_pid();
        expect!("M301 E1 P10 I0.5 D100\n", "ok", ["ok"]);
        ensure!(extra(1).lock().await.get_pid() == (10.0, 0.5, 100.0), "M301 E1 not applied", ());
        ensure!(processor.hot_end.lock().await.get_pid() == defaults, "M301 E1 changed the first hot-end", ());
        expect!("M503\n", "ok", ["M301 E1 P10.0 I0.5 D100.0"]);
        expect!("M500\n", "ok", ["ok"]);
        expect!("M502\n", "ok", ["ok"]);
        ensure!(extra(1).lock().await.get_pid() == defaults, "M502 did not reset the PID of T1", ());
        expect!("M501\n", "ok", ["ok"]);
        ensure!(extra(1).lock().await.get_pid() == (10.0, 0.5, 100.0), "M501 did not restore the PID of T1", ());
        expect!("M502\n", "ok", ["ok"]);
        expect!("M500\n", "ok", ["ok"]);
        // Its autotune: heater 1, within its MAXTEMP
        expect!("M303 E1 S999\n", "\n", [ERR, "PID Autotune failed! Temperature too high"]);
        // The driver of each extruder takes the current of E (M907 E: by default, the VREF one)
        #[cfg(feature = "with-trinamic")]
        {
            use printhor_hwi_native::test_hooks::{trinamic_extruder_run_current, trinamic_run_current};
            expect!("M907 E430\n", "ok", ["ok"]);
            let first = trinamic_run_current(hwa::CoordSel::E);
            ensure!(first == Some((true, 13, 6)), "M907 E430 on the driver of T0", first);
            ensure!(trinamic_extruder_run_current(1) == first, "M907 E430 on the driver of T1", trinamic_extruder_run_current(1));
            expect!("M502\n", "ok", ["ok"]);
            ensure!(trinamic_extruder_run_current(1).is_none(), "M502 on the driver of T1", trinamic_extruder_run_current(1));
        }
        restore();
        end_test(test_name);
    }

    // Separator
    hwa::info!("##");

    // T48: the laser/spindle tool of an FDM machine (`T<NUM_EXTRUDERS>`). Selected, the G-code
    // positions are those of its tip, shifted by its offset (M218: from the probe, from the nozzle
    // without one): the machine does not move at the tool change, `G1` to a point takes the tip
    // there, the homing keeps the frame of the tool, a nozzle selected again switches the laser
    // off. M218 reports and sets the offset (only of that tool), M503 lists it, M502 restores it.
    // With a probe, M851 moves the tip too
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-port-1",
        laser_spindle_tool,
        feature = "with-x-axis",
        feature = "with-y-axis",
        feature = "with-z-axis",
        not(feature = "with-motion-anthropomorphic-kinematics"),
        not(feature = "with-motion-core-xy-kinematics")
    ))]
    {
        let test_name = "T48 [Laser/spindle tool offset (T<n>, M218)]";
        begin_test(test_name);
        use crate::processing::LASER_SPINDLE_TOOL;
        use embassy_time::Duration;
        use printhor_hwi_native::simulation;
        let wait = Duration::from_secs(60);
        macro_rules! fail {
            ($($arg:tt)*) => {{
                hwa::error!("{}: {}", test_name, alloc::format!($($arg)*).as_str());
                finish_task(Err(test_name));
                return;
            }};
        }
        macro_rules! expect {
            ($line:expr, $needle:expr, $must:expr) => {{
                let line: &str = $line;
                expect_err_if(line, &$must);
                let out = serial_until(line, $needle, wait).await;
                if !$must.iter().all(|m: &&str| out.contains(m)) {
                    fail!("{:?} answered: {:?}", line, out);
                }
                out
            }};
        }
        // The logical X, Y, Z of M114
        fn logical(out: &str) -> Option<[f64; 3]> {
            let value = |axis: &str| out.split_whitespace().find_map(|w| w.strip_prefix(axis)).and_then(|v| v.parse::<f64>().ok());
            Some([value("X:")?, value("Y:")?, value("Z:")?])
        }
        let spm = processor.motion_planner.motion_config().get_steps_per_space_unit_as_vector();
        let spm = [spm.x, spm.y, spm.z].map(|v| v.map(|v| v.to_f64()).unwrap_or(0.0));
        let laser = alloc::format!("T{}\n", LASER_SPINDLE_TOOL);
        let offset = [20.0, -10.0, -2.0];
        // The probe offset (M851), from the nozzle: the laser/spindle offset is from the probe
        let probe_offset = || {
            #[cfg(feature = "with-probe")]
            {
                let p = processor.motion_planner.motion_config().get_probe_offset();
                [p.x, p.y, p.z].map(|v| v.map(|v| v.to_f64()).unwrap_or(0.0))
            }
            #[cfg(not(feature = "with-probe"))]
            {
                [0.0f64; 3]
            }
        };
        let probe = probe_offset();
        // The tip from the nozzle
        let tip_offset: [f64; 3] = core::array::from_fn(|i| offset[i] + probe[i]);

        #[cfg(feature = "with-ps-on")]
        expect!("M80\n", "ok", ["ok"]);
        expect!("G28\n", "ok", ["ok"]);
        expect!("M400\n", "ok", ["ok"]);
        expect!("G90\n", "ok", ["ok"]);
        let set = alloc::format!("M218 T{} X20 Y-10 Z-2\n", LASER_SPINDLE_TOOL);
        expect!(set.as_str(), "ok", ["ok"]);
        let tool = alloc::format!("M218 T{} X20", LASER_SPINDLE_TOOL);
        expect!("M218\n", "ok", [tool.as_str(), "Y-10", "Z-2"]);
        expect!("M503\n", "ok", [tool.as_str(), "Y-10", "Z-2"]);
        // Only the laser/spindle has an offset: the nozzles are the slicer's
        expect!("M218 T0 X1\n", "\n", [ERR, "only T"]);

        expect!("G1 X50 Y50 Z10 F6000\n", "ok", ["ok"]);
        expect!("M400\n", "ok", ["ok"]);
        let reference = simulation::head_position();
        let nozzle = match logical(expect!("M114\n", "ok", ["X:"]).as_str()) {
            Some(p) => p,
            None => fail!("M114 without X/Y/Z"),
        };

        // The tool change shifts the coordinates, the machine stays: the tip is where it is
        expect!(laser.as_str(), "ok", ["ok"]);
        if simulation::head_position() != reference {
            fail!("the tool change moved the machine: {:?} vs {:?}", simulation::head_position(), reference);
        }
        let tip = logical(expect!("M114\n", "ok", ["X:"]).as_str());
        if !tip.is_some_and(|t| (0..3).all(|i| (t[i] - (nozzle[i] + tip_offset[i])).abs() < 0.01)) {
            fail!("M114 with the laser/spindle: {:?}, expected {:?} + {:?} (M218 {:?} + M851 {:?})", tip, nozzle, tip_offset, offset, probe);
        }
        // The same point for the tip: the nozzle goes the offset the other way
        expect!("G1 X50 Y50 Z10 F6000\n", "ok", ["ok"]);
        expect!("M400\n", "ok", ["ok"]);
        let at = simulation::head_position();
        for i in 0..3 {
            let expected = reference[i] as f64 - tip_offset[i] * spm[i];
            if (at[i] as f64 - expected).abs() > 1.0 {
                fail!("axis {} at {} steps with the laser/spindle at the point, expected {}", i, at[i], expected);
            }
        }
        // The homing keeps the frame of the tool: the same point of the machine as with the nozzle
        expect!("G28\n", "ok", ["ok"]);
        expect!("M400\n", "ok", ["ok"]);
        let homed_laser = logical(expect!("M114\n", "ok", ["X:"]).as_str());
        let homed_head = simulation::head_position();
        // Back to the nozzle: the laser off (after the queued moves), the coordinates back
        expect!("M3 S255\n", "ok", ["ok"]);
        expect!("M400\n", "ok", ["ok"]);
        if processor._laser.lock().await.get_power() == 0.0 {
            fail!("M3 S255 left the laser off");
        }
        expect!("T0\n", "ok", ["ok"]);
        if processor._laser.lock().await.get_power() != 0.0 {
            fail!("the laser stayed on with the nozzle selected");
        }
        if simulation::head_position() != homed_head {
            fail!("T0 moved the machine");
        }
        let homed_nozzle = logical(expect!("M114\n", "ok", ["X:"]).as_str());
        match (homed_laser, homed_nozzle) {
            (Some(l), Some(n)) if (0..3).all(|i| (l[i] - (n[i] + tip_offset[i])).abs() < 0.01) => {}
            _ => fail!("after G28: {:?} with the laser/spindle, {:?} with the nozzle", homed_laser, homed_nozzle),
        }
        // M218 with the laser/spindle selected: its positions follow at once
        expect!(laser.as_str(), "ok", ["ok"]);
        expect!("M218 X25\n", "ok", ["ok"]);
        let moved = logical(expect!("M114\n", "ok", ["X:"]).as_str());
        if !moved.is_some_and(|m| (m[0] - (homed_nozzle.map(|n| n[0]).unwrap_or(0.0) + 25.0 + probe[0])).abs() < 0.01) {
            fail!("M218 X25 with the laser/spindle selected: M114 {:?}", moved);
        }
        // With a probe, M851 moves the tip as well (its offset is from the probe), at once
        #[cfg(feature = "with-probe")]
        {
            let probe_x = alloc::format!("M851 X{}\n", probe[0] + 3.0);
            expect!(probe_x.as_str(), "ok", ["ok"]);
            let shifted = logical(expect!("M114\n", "ok", ["X:"]).as_str());
            if !matches!((shifted, moved), (Some(s), Some(m)) if (s[0] - (m[0] + 3.0)).abs() < 0.01) {
                fail!("M851 X+3 with the laser/spindle selected: M114 {:?}, expected X {:?} + 3", shifted, moved);
            }
            let restore = alloc::format!("M851 X{}\n", probe[0]);
            expect!(restore.as_str(), "ok", ["ok"]);
        }
        // M502: the default offsets (M218 0, the default M851), also in the frame of the tool
        // still selected
        expect!("M502\n", "ok", ["ok"]);
        let probe = probe_offset();
        let reset = logical(expect!("M114\n", "ok", ["X:"]).as_str());
        if !matches!((reset, homed_nozzle), (Some(r), Some(n)) if (0..3).all(|i| (r[i] - (n[i] + probe[i])).abs() < 0.01)) {
            fail!("M502 with the laser/spindle selected: M114 {:?}, expected {:?} + M851 {:?}", reset, homed_nozzle, probe);
        }
        expect!("M218\n", "ok", ["X0", "Y0", "Z0"]);
        expect!("T0\n", "ok", ["ok"]);
        end_test(test_name);
    }

    // Separator
    hwa::info!("##");

    // An unrecoverable failure of the start-up (e.g. a task that could not be spawned): raised as
    // the start-up does, then reported as at its end. Published (SYS_BOOT_FAILURE, which M999 does
    // not clear), and every command refused with its cause, also those of the alarm mode, but the
    // reset (M79). The last scenario: the failure is final
    // Not in the plot binaries (s-plot-bin): their start-up is their own (no report of a failure)
    #[cfg(all(
        test,
        feature = "native",
        feature = "with-serial-port-1",
        feature = "with-motion",
        not(feature = "with-motion-anthropomorphic-kinematics"),
        not(feature = "s-plot-bin")
    ))]
    {
        let test_name = "T99 [An unrecoverable failure of the start-up]";
        begin_test(test_name);
        use embassy_time::Duration;
        macro_rules! fail {
            ($what:expr, $out:expr) => {{
                hwa::error!("{}: {}: {:?}", test_name, $what, $out);
                finish_task(Err(test_name));
                return;
            }};
        }
        if hwa::init_failed() || event_bus.has_flags(EventFlags::SYS_BOOT_FAILURE).await {
            fail!("a failure before it was raised", hwa::init_failure());
        }
        expect_err("the start-up fails: every command is refused from then on");
        hwa::raise_init_failure("integration test");
        // The first failure is the one reported
        hwa::raise_init_failure("integration test (second)");
        if hwa::init_failure() != Some("integration test") {
            fail!("not the first failure", hwa::init_failure());
        }
        crate::report_init_failure(&event_bus, &processor, "integration test").await;
        if !event_bus.has_flags(EventFlags::SYS_BOOT_FAILURE).await {
            fail!("SYS_BOOT_FAILURE not published", "");
        }
        // M79 runs (a reset, to restart without a power cycle). Not sent: on the simulator, it ends
        // the process
        if !crate::tasks::task_control::allowed_after_init_failure(&crate::processing::GCodeValue::M79)
            || crate::tasks::task_control::allowed_after_init_failure(&crate::processing::GCodeValue::M999)
        {
            fail!("the commands allowed after the failure: not the reset (M79) alone", "");
        }
        let mut lines = alloc::vec!["M105\n", "M115\n", "M117 hello\n", "M999\n", "G28\n", "G1 X1\n", "M114\n"];
        #[cfg(feature = "with-print-job")]
        lines.extend(["M23 TESTS/M2.G\n", "M24\n"]);
        for line in lines {
            let out = serial_until(line, "ok", Duration::from_secs(5)).await;
            if !out.contains("Printer halted: integration test failed at start-up")
                || !out.contains("(InitFailure)")
                || !out.lines().any(|l| l.starts_with("ok"))
            {
                fail!(alloc::format!("{:?} not refused", line), out);
            }
        }
        // Not cleared (M999 included)
        if !event_bus.has_flags(EventFlags::SYS_BOOT_FAILURE).await {
            fail!("SYS_BOOT_FAILURE cleared", "");
        }
        end_test(test_name);
    }

    // Separator
    hwa::info!("##");

    embassy_time::Timer::after(embassy_time::Duration::from_millis(100)).await;
    hwa::info!("# Integration_task END.");
    finish_task(Ok(()));
    cfg_if::cfg_if! {
        if #[cfg(test)] {
        }
        else if #[cfg(feature = "native")] {
            // In native simulator, we
            std::process::exit(0)
        }
        else {
            // Otherwise... lets say someone wants to do integrated tests in baremetal...
            // just let the task passing away
        }
    }
}

/// Appends the checksum of a G-code line (the XOR of its bytes, as in RepRap hosts) and the end of
/// line.
#[cfg(all(test, feature = "native", feature = "with-serial-port-1"))]
fn with_checksum(line: &str) -> alloc::string::String {
    let sum = line.bytes().fold(0u8, |acc, b| acc ^ b);
    alloc::format!("{}*{}\n", line, sum)
}

/// Sends `line` to serial port 1, as a host would, and returns what the firmware wrote back to that
/// port: everything up to the terminal response (`ok` or `error`) plus the lines that follow it
/// shortly (e.g. `echo:` messages), or whatever arrived within 1 s if there is no terminal response.
#[cfg(all(test, feature = "native", feature = "with-serial-port-1"))]
async fn serial_exchange(line: &str) -> alloc::string::String {
    serial_exchange_timeout(line, embassy_time::Duration::from_secs(1)).await
}

/// Same as [serial_exchange] with a custom timeout to wait for the terminal response
#[cfg(all(test, feature = "native", feature = "with-serial-port-1"))]
async fn serial_exchange_timeout(
    line: &str,
    timeout: embassy_time::Duration,
) -> alloc::string::String {
    use embassy_time::{Duration, Instant, Timer};
    use printhor_hwi_native::test_hooks;
    test_hooks::serial_port_1_capture_start();
    test_hooks::serial_port_1_input(line.as_bytes()).await;
    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline {
        let out = test_hooks::serial_port_1_captured();
        // Every command ends with `ok` (also after an `error` line)
        if out.lines().any(|l| l.starts_with("ok")) {
            Timer::after(RESPONSE_GRACE).await;
            break;
        }
        Timer::after(Duration::from_millis(5)).await;
    }
    test_hooks::serial_port_1_capture_stop()
}

/// How long the lines that follow a terminal response are still captured (e.g. a second `ok`,
/// that the checks must see). The simulator writes a response at once: a few ms are enough.
#[cfg(all(test, feature = "native", feature = "with-serial-port-1"))]
const RESPONSE_GRACE: embassy_time::Duration = embassy_time::Duration::from_millis(30);

/// Sends `line` to serial port 1 and checks that it gets exactly one `ok` (also after an `error`
/// line, as in T17) and that the response contains every text of `must`.
#[cfg(all(test, feature = "native", feature = "with-serial-port-1"))]
#[allow(unused)]
async fn serial_expect(line: &str, must: &[&str]) -> Result<alloc::string::String, alloc::string::String> {
    let out = serial_exchange(line).await;
    let oks = out.lines().filter(|l| l.starts_with("ok")).count();
    if oks == 1 && must.iter().all(|m| out.contains(m)) {
        Ok(out)
    } else {
        Err(alloc::format!("{:?} answered {:?}", line, out))
    }
}

/// Sends several lines at once and waits until `n` of them are answered (`ok`), for `timeout` at
/// most. Returns the output
#[cfg(all(test, feature = "native", feature = "with-serial-port-1"))]
#[allow(unused)]
async fn serial_oks(lines: &str, n: usize, timeout: embassy_time::Duration) -> alloc::string::String {
    use embassy_time::{Duration, Instant, Timer};
    use printhor_hwi_native::test_hooks;
    test_hooks::serial_port_1_capture_start();
    test_hooks::serial_port_1_input(lines.as_bytes()).await;
    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline {
        if test_hooks::serial_port_1_captured().lines().filter(|l| l.starts_with("ok")).count() >= n {
            Timer::after(RESPONSE_GRACE).await;
            break;
        }
        Timer::after(Duration::from_millis(5)).await;
    }
    test_hooks::serial_port_1_capture_stop()
}

/// Sends `line` to serial port 1 and returns what the firmware wrote back until `needle` appears
/// (plus the lines that follow it shortly) or the timeout expires.
#[cfg(all(
    test,
    feature = "native",
    feature = "with-serial-port-1",
    feature = "with-motion",
    not(feature = "with-motion-anthropomorphic-kinematics")
))]
async fn serial_until(
    line: &str,
    needle: &str,
    timeout: embassy_time::Duration,
) -> alloc::string::String {
    use embassy_time::{Duration, Instant, Timer};
    use printhor_hwi_native::test_hooks;
    test_hooks::serial_port_1_capture_start();
    test_hooks::serial_port_1_input(line.as_bytes()).await;
    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline {
        if test_hooks::serial_port_1_captured().contains(needle) {
            Timer::after(RESPONSE_GRACE).await;
            break;
        }
        Timer::after(Duration::from_millis(5)).await;
    }
    test_hooks::serial_port_1_capture_stop()
}

/// Waits until `flags` become set (`set`) or cleared, for `timeout_s` at most, going through every
/// status published (a transition is not missed however short). Returns whether they did
#[allow(unused)]
async fn wait_transition<M: hwa::AsyncRawMutex>(
    subscriber: &mut EventBusSubscriber<'static, M>,
    flags: EventFlags,
    set: bool,
    timeout_s: u64,
) -> bool {
    // Fails at once on SYS_ALARM, unless it is what is waited for (see ft_wait_for)
    let what = if set { EventStatus::containing(flags) } else { EventStatus::not_containing(flags) };
    matches!(
        embassy_time::with_timeout(embassy_time::Duration::from_secs(timeout_s), subscriber.ft_wait_for(what)).await,
        Ok(Ok(()))
    )
}

/// Starts a test scenario: the simulated machine goes back to its configured initial state (the
/// head 100 steps away from every end-stop, the heaters cold), so every scenario homes and heats
/// from the same, known situation, whatever the previous ones did.
fn begin_test(test_name: &str) {
    hwa::info!("## {} - BEGIN", test_name);
    TEST_START.store(embassy_time::Instant::now().as_millis(), core::sync::atomic::Ordering::Relaxed);
    #[cfg(feature = "native")]
    printhor_hwi_native::simulation::reset();
}

/// Announces that the next step must fail: the warnings and errors it logs are expected
#[allow(unused)]
fn expect_err(what: &str) {
    hwa::info!("Expecting Err: {}", what);
}

/// Announces an expected failure when the response of `line` must be an error (see [expect_err])
#[allow(unused)]
fn expect_err_if(line: &str, must: &[&str]) {
    if must.iter().any(|m| m.contains(ERR) || m.contains("Resend") || m.contains("open failed")) {
        hwa::info!("Expecting Err: {:?} is rejected", line.trim_end());
    }
}

/// Ends a test scenario, reporting how long it took (since [begin_test])
fn end_test(test_name: &str) {
    let start = TEST_START.load(core::sync::atomic::Ordering::Relaxed);
    let elapsed = embassy_time::Instant::now().as_millis().saturating_sub(start);
    hwa::info!("## {} - END ({}.{:03} s)", test_name, elapsed / 1000, elapsed % 1000);
}

/// When the current scenario started (ms), see [begin_test]
static TEST_START: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);

fn finish_task(success: Result<(), &'static str>) {
    #[cfg(test)]
    if let Err(name) = success {
        INTEGRATION_FAILURE.lock().unwrap().get_or_insert(name);
    }
    INTEGRATION_STATUS.signal(success.is_err());
    if let Some(_msg) = success.err() {
        cfg_if::cfg_if! {
            if #[cfg(all(not(test), feature = "native"))] {
                panic!("Test {} failed", _msg);
            }
            else {
                hwa::error!("Test {} failed", _msg);
            }
        }
    }
    #[cfg(test)]
    hwa::Contract::sys_stop();
    // In native simulator, we need to exit
}

#[cfg(not(feature = "s-plot-bin"))]
#[cfg(test)]
mod integration_test {
    use crate::hwa;
    use crate::tasks::task_integration::{INTEGRATION_FAILURE, INTEGRATION_STATUS};
    use std::marker::PhantomData;
    use std::sync::{Condvar, Mutex};

    struct Signaler {
        mutex: Mutex<bool>,
        condvar: Condvar,
    }

    impl Signaler {
        fn new() -> Self {
            Self {
                mutex: Mutex::new(false),
                condvar: Condvar::new(),
            }
        }

        fn wait(&self) {
            let mut signaled = self.mutex.lock().unwrap();
            while !*signaled {
                signaled = self.condvar.wait(signaled).unwrap();
            }
            *signaled = false;
        }
    }

    pub struct MockedExecutor {
        inner: embassy_executor::raw::Executor,
        not_send: PhantomData<*mut ()>,
        signaler: &'static Signaler,
    }

    impl MockedExecutor {
        /// Create a new Executor.
        pub fn new() -> Self {
            let signaler = Box::leak(Box::new(Signaler::new()));
            Self {
                inner: embassy_executor::raw::Executor::new(signaler as *mut Signaler as *mut ()),
                not_send: PhantomData,
                signaler,
            }
        }

        pub fn run(&'static mut self, init: impl FnOnce(embassy_executor::Spawner)) {
            init(self.inner.spawner());

            loop {
                unsafe { self.inner.poll() };
                if INTEGRATION_STATUS.signaled() {
                    break;
                }
                self.signaler.wait()
            }
        }
    }

    /// The integration test entry-point
    #[embassy_executor::task(pool_size = 1)]
    async fn mocked_main(spawner: embassy_executor::Spawner) {
        crate::printhor_main(spawner, false).await;
        // The signaled value is `true` on failure. In practice the executor stops polling as soon
        // as the status is signaled, so the outcome is checked by [do_integration_test].
        if INTEGRATION_STATUS.wait().await {
            panic!("Integration task Failed");
        } else {
            hwa::info!("Integration task Succeeded");
        }
    }

    #[test]
    fn do_integration_test() {
        std::env::set_current_dir(std::env::current_dir().unwrap().parent().unwrap()).unwrap();
        // A USB socket of this run only: other simulators running at the same time (another test
        // run, an interactive simulator) would otherwise answer the USB scenarios
        #[cfg(all(feature = "native", feature = "with-serial-usb", feature = "with-serial-port-1"))]
        let usb_socket = printhor_hwi_native::test_hooks::use_private_usb_socket();
        // The executor runs in a thread of its own, with a large stack: in an unoptimized build the
        // poll function of [super::task_integration] takes ~0.6 MB of stack, and unwinding a panic
        // through it (the unwinder of macOS parses its unwind information on the stack, ~1.5 MB)
        // overflowed the 2 MB of a test thread: the process aborted and the panic message was lost
        let runner = std::thread::Builder::new()
            .name("integration-executor".into())
            .stack_size(16 * 1024 * 1024)
            .spawn(|| {
                // 1. Init embassy runtime
                let executor = hwa::make_static_ref!("Executor", MockedExecutor, MockedExecutor::new());

                // 2. Spawn the [mocked_main] task
                executor.run(|spawner| {
                    let _tk = spawner.spawn(mocked_main(spawner).unwrap());
                });
            })
            .unwrap();
        let outcome = runner.join();
        hwa::info!("executor gone...");
        #[cfg(all(feature = "native", feature = "with-serial-usb", feature = "with-serial-port-1"))]
        let _ = std::fs::remove_file(usb_socket);
        // A panic of the executor thread fails the test with its own message
        if let Err(panic) = outcome {
            std::panic::resume_unwind(panic);
        }
        if let Some(scenario) = INTEGRATION_FAILURE.lock().unwrap().take() {
            panic!("Integration scenario {} failed", scenario);
        }
    }
}
