#include <time.h>
/* -*- Mode: C; tab-width: 4; indent-tabs-mode: nil; c-basic-offset: 4 -*- */
/*
 * qmicli -- Command line interface to control QMI devices
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 *
 * Copyright (C) 2018 Thomas Weißschuh <thomas@weissschuh.net>
 * Copyright (C) 2018 Aleksander Morgado <aleksander@aleksander.es>
 */

#include "config.h"

#include <stdio.h>
#include <stdlib.h>
#include <locale.h>
#include <string.h>

#include <glib.h>
#include <gio/gio.h>

#include <libqmi-glib.h>

#include "qmicli.h"
#include "qmicli-helpers.h"

#if defined HAVE_QMI_SERVICE_LOC

#undef VALIDATE_MASK_NONE
#define VALIDATE_MASK_NONE(str) (str ? str : "none")

/* Context */

typedef enum {
    MONITORING_STEP_FIRST,
    MONITORING_STEP_REGISTER_EVENTS,
    MONITORING_STEP_SETUP_TIMEOUT,
    MONITORING_STEP_ONGOING,
} MonitoringStep;

typedef struct {
    QmiDevice      *device;
    QmiClientLoc   *client;
    GCancellable   *cancellable;
    guint           timeout_id;
    gulong          xtra_validity_indication_id;
    gboolean        xtra_response_ok;
    gboolean        xtra_indication_seen;
    gboolean        xtra_indication_ok;
    gchar          *xtra_data;
    gsize           xtra_size;
    guint16         xtra_part;
    guint16         xtra_total_parts;
    MonitoringStep  monitoring_step;
    guint           position_report_indication_id;
    guint           nmea_indication_id;
    guint           gnss_sv_info_indication_id;
    guint           engine_state_indication_id;
    gulong          raw_indication_id;
    guint64         raw_measurement_count;
    guint64         raw_measurement_tlv_count;
    guint           delete_assistance_data_indication_id;
    guint           get_nmea_types_indication_id;
    guint           set_nmea_types_indication_id;
    guint           get_operation_mode_indication_id;
    guint           set_operation_mode_indication_id;
    gboolean        mode_response_ok;
    gboolean        mode_indication_seen;
    gboolean        mode_indication_ok;
    gulong          monitoring_cancel_id;
    guint           get_engine_lock_indication_id;
    guint           set_engine_lock_indication_id;
    gulong v7_indication_id;
    gboolean v7_response_ok;
    gboolean v7_indication_seen;
    gboolean v7_indication_ok;
} Context;
static Context *ctx;

/* Options */
static gint     session_id;
static gboolean start_flag;
static gint diagnose_secs;
static gint monitor_secs;
static gboolean raw_measurements_flag;
static gboolean assistance_requests_flag;
static gboolean time_sync_monitor_flag;
static gboolean engine_debug_flag;
static gboolean optional_events_retried;
static gint power_mode;

#define VIOLET_TIME_SYNC_MASK G_GUINT64_CONSTANT(0x800)
#define VIOLET_ENGINE_DEBUG_MASK G_GUINT64_CONSTANT(0x0002000000000000)

#define VIOLET_ASSISTANCE_MASK G_GUINT64_CONSTANT(0x70)
#define VIOLET_MEASUREMENT_MASK G_GUINT64_CONSTANT(0x01000000)
#define VIOLET_MEASUREMENT_IND 0x0086
static gboolean diagnose_stopping;
static gboolean diagnose_start_pending;
static gboolean diagnose_start_failed;

static gboolean stop_flag;
static gboolean get_position_report_flag;
static gboolean get_gnss_sv_info_flag;
static gint     timeout;
static gboolean follow_position_report_flag;
static gboolean follow_gnss_sv_info_flag;
static gboolean follow_nmea_flag;
static gboolean delete_assistance_data_flag;
static gboolean get_nmea_types_flag;
static gchar   *set_nmea_types_str;
static gboolean get_operation_mode_flag;
static gchar   *set_operation_mode_str;
static gboolean get_engine_lock_flag;
static gchar   *set_engine_lock_str;
static gboolean get_xtra_validity_flag;
static gboolean get_xtra_source_flag;
static gchar *inject_utc_str;
static gchar *inject_xtra_file;
static gboolean noop_flag;
static gboolean v7_service_revision_flag;
static gboolean v7_fix_criteria_flag;
static gboolean v7_low_power_mode_flag;
static gboolean v7_engine_config_flag;

#define DEFAULT_LOC_TIMEOUT_SECS 30

static GOptionEntry entries[] = {
    { "loc-get-service-revision", 0, 0,
      G_OPTION_ARG_NONE, &v7_service_revision_flag,
      "Query GNSS service revision", NULL },

    { "loc-get-fix-criteria", 0, 0,
      G_OPTION_ARG_NONE, &v7_fix_criteria_flag,
      "Query GNSS fix criteria", NULL },

    { "loc-get-low-power-mode", 0, 0,
      G_OPTION_ARG_NONE, &v7_low_power_mode_flag,
      "Query GNSS low power mode", NULL },

    { "loc-get-engine-config", 0, 0,
      G_OPTION_ARG_NONE, &v7_engine_config_flag,
      "Query GNSS engine config", NULL },

    { "loc-time-sync-monitor", 0, 0,
      G_OPTION_ARG_NONE, &time_sync_monitor_flag,
      "Passively monitor sensor time synchronization requests", NULL },
    { "loc-engine-debug", 0, 0,
      G_OPTION_ARG_NONE, &engine_debug_flag,
      "Monitor optional Qualcomm engine debug events", NULL },
    { "loc-power-mode", 0, 0,
      G_OPTION_ARG_INT, &power_mode,
      "Request M1 full power in a diagnostic session", "1" },
    { "loc-assistance-requests", 0, 0,
      G_OPTION_ARG_NONE, &assistance_requests_flag,
      "Monitor modem assistance requests", NULL },
    { "loc-get-xtra-source", 0, 0,
      G_OPTION_ARG_NONE, &get_xtra_source_flag,
      "Query modem XTRA source and size limits", NULL },
    { "loc-inject-utc-time", 0, 0,
      G_OPTION_ARG_STRING, &inject_utc_str,
      "Inject system UTC with explicit uncertainty in milliseconds",
      "UNCERTAINTY_MS" },
    { "loc-inject-xtra-file", 0, 0,
      G_OPTION_ARG_FILENAME, &inject_xtra_file,
      "Inject XTRA file with multipart acknowledgment", "FILE" },
    { "loc-get-xtra-validity", 0, 0,
      G_OPTION_ARG_NONE, &get_xtra_validity_flag,
      "Query predicted orbit data validity", NULL },
    { "loc-raw-measurements", 0, 0, G_OPTION_ARG_NONE, &raw_measurements_flag,
      "Capture raw GNSS measurements with loc-monitor", NULL },
    {
        "loc-monitor", 0, 0, G_OPTION_ARG_INT, &monitor_secs,
        "Passively monitor GNSS events for specified seconds",
        "[SECS]"
    },
    {
        "loc-diagnose", 0, 0, G_OPTION_ARG_INT, &diagnose_secs,
        "Start GNSS tracking and monitor reports for specified seconds",
        "[SECS]",
    },
#if defined HAVE_QMI_MESSAGE_LOC_START || defined HAVE_QMI_MESSAGE_LOC_STOP
    {
        "loc-session-id", 0, 0, G_OPTION_ARG_INT, &session_id,
        "Session ID for the LOC session",
        "[ID]",
    },
#endif
#if defined HAVE_QMI_MESSAGE_LOC_START
    {
        "loc-start", 0, 0, G_OPTION_ARG_NONE, &start_flag,
        "Start location gathering",
        NULL,
    },
#endif
#if defined HAVE_QMI_MESSAGE_LOC_STOP
    {
        "loc-stop", 0, 0, G_OPTION_ARG_NONE, &stop_flag,
        "Stop location gathering",
        NULL,
    },
#endif
#if defined HAVE_QMI_INDICATION_LOC_POSITION_REPORT && defined HAVE_QMI_MESSAGE_LOC_REGISTER_EVENTS
    {
        "loc-get-position-report", 0, 0, G_OPTION_ARG_NONE, &get_position_report_flag,
        "Get position reported by the location module",
        NULL,
    },
#endif
#if defined HAVE_QMI_INDICATION_LOC_GNSS_SV_INFO && defined HAVE_QMI_MESSAGE_LOC_REGISTER_EVENTS
    {
        "loc-get-gnss-sv-info", 0, 0, G_OPTION_ARG_NONE, &get_gnss_sv_info_flag,
        "Show GNSS space vehicle info",
        NULL,
    },
#endif
#if (defined HAVE_QMI_INDICATION_LOC_POSITION_REPORT || defined HAVE_QMI_INDICATION_LOC_GNSS_SV_INFO) && \
    defined HAVE_QMI_MESSAGE_LOC_REGISTER_EVENTS
    {
        "loc-timeout", 0, 0, G_OPTION_ARG_INT, &timeout,
        "Maximum time to wait for information in `--loc-get-position-report' and `--loc-get-gnss-sv-info' (default 30s)",
        "[SECS]",
    },
#endif
#if defined HAVE_QMI_INDICATION_LOC_POSITION_REPORT && defined HAVE_QMI_MESSAGE_LOC_REGISTER_EVENTS
    {
        "loc-follow-position-report", 0, 0, G_OPTION_ARG_NONE, &follow_position_report_flag,
        "Follow all position updates reported by the location module indefinitely",
        NULL,
    },
#endif
#if defined HAVE_QMI_INDICATION_LOC_GNSS_SV_INFO && defined HAVE_QMI_MESSAGE_LOC_REGISTER_EVENTS
    {
        "loc-follow-gnss-sv-info", 0, 0, G_OPTION_ARG_NONE, &follow_gnss_sv_info_flag,
        "Follow all GNSS space vehicle info updates reported by the location module indefinitely",
        NULL,
    },
#endif
#if defined HAVE_QMI_INDICATION_LOC_NMEA && defined HAVE_QMI_MESSAGE_LOC_REGISTER_EVENTS
    {
        "loc-follow-nmea", 0, 0, G_OPTION_ARG_NONE, &follow_nmea_flag,
        "Follow all NMEA trace updates reported by the location module indefinitely",
        NULL,
    },
#endif
#if defined HAVE_QMI_MESSAGE_LOC_DELETE_ASSISTANCE_DATA
    {
        "loc-delete-assistance-data", 0, 0, G_OPTION_ARG_NONE, &delete_assistance_data_flag,
        "Delete positioning assistance data",
        NULL,
    },
#endif
#if defined HAVE_QMI_MESSAGE_LOC_GET_NMEA_TYPES
    { "loc-get-nmea-types", 0, 0, G_OPTION_ARG_NONE, &get_nmea_types_flag,
      "Get list of enabled NMEA traces",
      NULL
    },
#endif
#if defined HAVE_QMI_MESSAGE_LOC_SET_NMEA_TYPES
    { "loc-set-nmea-types", 0, 0, G_OPTION_ARG_STRING, &set_nmea_types_str,
      "Set list of enabled NMEA traces",
      "[type1|type2|type3...]"
    },
#endif
#if defined HAVE_QMI_MESSAGE_LOC_GET_OPERATION_MODE
    { "loc-get-operation-mode", 0, 0, G_OPTION_ARG_NONE, &get_operation_mode_flag,
      "Get operation mode",
      NULL
    },
#endif
#if defined HAVE_QMI_MESSAGE_LOC_SET_OPERATION_MODE
    { "loc-set-operation-mode", 0, 0, G_OPTION_ARG_STRING, &set_operation_mode_str,
      "Set operation mode",
      "[default|msb|msa|standalone|cellid|wwan]"
    },
#endif
#if defined HAVE_QMI_MESSAGE_LOC_GET_ENGINE_LOCK
    { "loc-get-engine-lock", 0, 0, G_OPTION_ARG_NONE, &get_engine_lock_flag,
      "Get engine lock status",
      NULL
    },
#endif
#if defined HAVE_QMI_MESSAGE_LOC_SET_ENGINE_LOCK
    { "loc-set-engine-lock", 0, 0, G_OPTION_ARG_STRING, &set_engine_lock_str,
      "Set engine lock status",
      "[none|mi|mt|all]"
    },
#endif
    { "loc-noop", 0, 0, G_OPTION_ARG_NONE, &noop_flag,
      "Just allocate or release a LOC client. Use with `--client-no-release-cid' and/or `--client-cid'",
      NULL
    },
    { NULL, 0, 0, 0, NULL, NULL, NULL }
};

GOptionGroup *
qmicli_loc_get_option_group (void)
{
    GOptionGroup *group;

    group = g_option_group_new ("loc",
                                "LOC options:",
                                "Show location options", NULL, NULL);
    g_option_group_add_entries (group, entries);

    return group;
}

gboolean
qmicli_loc_options_enabled (void)
{
    static guint n_actions = 0;
    static gboolean checked = FALSE;
    gboolean follow_action;

    if (checked)
        return !!n_actions;

    /* Let's define the following actions:
     *  - Start location engine
     *  - Stop location engine
     *  - Show current position (oneshot).
     *  - Show current satellite info (oneshot).
     *  - Follow updates indefinitely, including either position, satellite info or NMEA traces.
     *  - Other single-request operations.
     */
    follow_action = !!(follow_position_report_flag + follow_gnss_sv_info_flag + follow_nmea_flag);
    n_actions = (!!monitor_secs + !!diagnose_secs + start_flag +
                 stop_flag +
                 get_position_report_flag +
                 get_gnss_sv_info_flag +
                 follow_action +
                 delete_assistance_data_flag +
                 get_nmea_types_flag +
                 !!set_nmea_types_str +
                 get_operation_mode_flag +
                 !!set_operation_mode_str +
                 get_engine_lock_flag +
                 !!set_engine_lock_str +
                 get_xtra_source_flag +
                 !!inject_utc_str +
                 !!inject_xtra_file +
                 get_xtra_validity_flag +
                  v7_service_revision_flag +
                  v7_fix_criteria_flag +
                  v7_low_power_mode_flag +
                  v7_engine_config_flag +
                 noop_flag);

    if (assistance_requests_flag && monitor_secs <= 0 && diagnose_secs <= 0) {
        g_printerr ("error: assistance monitoring requires loc-monitor\n");
        exit (EXIT_FAILURE);
    }

    if (raw_measurements_flag && monitor_secs <= 0 && diagnose_secs <= 0) {
        g_printerr ("error: --loc-raw-measurements requires --loc-monitor\n");
        exit (EXIT_FAILURE);
    }

    if ((time_sync_monitor_flag || engine_debug_flag) &&
        monitor_secs <= 0 && diagnose_secs <= 0) {
        g_printerr ("error: diagnostic events require monitor or diagnose\n");
        exit (EXIT_FAILURE);
    }

    if (power_mode != 0 &&
        (power_mode != 1 || diagnose_secs <= 0)) {
        g_printerr ("error: M1 requires --loc-diagnose\n");
        exit (EXIT_FAILURE);
    }

    if (monitor_secs < 0 || monitor_secs > 3600) {
        g_printerr ("error: invalid monitor duration\n");
        exit (EXIT_FAILURE);
    }

    if (diagnose_secs < 0 || diagnose_secs > 3600) {
        g_printerr ("error: invalid diagnostic duration\n");
        exit (EXIT_FAILURE);
    }

    if (n_actions > 1) {
        g_printerr ("error: too many LOC actions requested\n");
        exit (EXIT_FAILURE);
    }

    if (session_id < 0 || session_id > G_MAXUINT8) {
        g_printerr ("error: invalid session ID: %d [0,%u]\n", session_id, G_MAXUINT8);
        exit (EXIT_FAILURE);
    }

    if (timeout < 0) {
        g_printerr ("error: invalid timeout: %d", timeout);
        exit (EXIT_FAILURE);
    }

    if (timeout > 0 && !(get_position_report_flag || get_gnss_sv_info_flag)) {
        g_printerr ("error: `--loc-timeout' is only applicable with `--loc-get-position-report' or `--loc-get-gnss-sv-info'\n");
        exit (EXIT_FAILURE);
    }

    /* Actions that require receiving QMI indication messages must specify that
     * indications are expected. */
    if (v7_service_revision_flag ||
        v7_fix_criteria_flag ||
        v7_low_power_mode_flag ||
        v7_engine_config_flag ||
        get_xtra_source_flag ||
        inject_utc_str || inject_xtra_file ||
        get_xtra_validity_flag ||
        monitor_secs || diagnose_secs ||
        get_position_report_flag ||
        get_gnss_sv_info_flag ||
        follow_action ||
        delete_assistance_data_flag ||
        get_nmea_types_flag ||
        set_nmea_types_str ||
        get_operation_mode_flag ||
        set_operation_mode_str ||
        get_engine_lock_flag ||
        set_engine_lock_str)
        qmicli_expect_indications ();

    checked = TRUE;
    return !!n_actions;
}

static void
context_free (Context *context)
{
    if (!context)
        return;

    if (context->timeout_id)
        g_source_remove (context->timeout_id);

    if (context->v7_indication_id)
        g_signal_handler_disconnect (
            context->client, context->v7_indication_id);

    g_free (context->xtra_data);

    if (context->xtra_validity_indication_id)
        g_signal_handler_disconnect (
            context->client,
            context->xtra_validity_indication_id);

    if (context->raw_indication_id) {
        g_signal_handler_disconnect (context->device, context->raw_indication_id);
        g_print ("MEAS_SUMMARY: packets=%" G_GUINT64_FORMAT
                 " tlvs=%" G_GUINT64_FORMAT "\n",
                 context->raw_measurement_count, context->raw_measurement_tlv_count);
    }

    if (context->position_report_indication_id)
        g_signal_handler_disconnect (context->client, context->position_report_indication_id);

    if (context->engine_state_indication_id)
        g_signal_handler_disconnect (
            context->client,
            context->engine_state_indication_id);

    if (context->gnss_sv_info_indication_id)
        g_signal_handler_disconnect (context->client, context->gnss_sv_info_indication_id);

    if (context->nmea_indication_id)
        g_signal_handler_disconnect (context->client, context->nmea_indication_id);

    if (context->delete_assistance_data_indication_id)
        g_signal_handler_disconnect (context->client, context->delete_assistance_data_indication_id);

    if (context->get_nmea_types_indication_id)
        g_signal_handler_disconnect (context->client, context->get_nmea_types_indication_id);

    if (context->set_nmea_types_indication_id)
        g_signal_handler_disconnect (context->client, context->set_nmea_types_indication_id);

    if (context->get_operation_mode_indication_id)
        g_signal_handler_disconnect (context->client, context->get_operation_mode_indication_id);

    if (context->set_operation_mode_indication_id)
        g_signal_handler_disconnect (context->client, context->set_operation_mode_indication_id);

    if (context->get_engine_lock_indication_id)
        g_signal_handler_disconnect (context->client, context->get_engine_lock_indication_id);

    if (context->set_engine_lock_indication_id)
        g_signal_handler_disconnect (context->client, context->set_engine_lock_indication_id);

    if (context->monitoring_cancel_id)
        g_signal_handler_disconnect (
            context->cancellable,
            context->monitoring_cancel_id);

    g_clear_object (&context->cancellable);
    g_clear_object (&context->client);
    g_clear_object (&context->device);
    g_slice_free (Context, context);
}

static void
operation_shutdown (gboolean operation_status)
{
    context_free (ctx);
    qmicli_async_operation_done (operation_status, FALSE);
}

#if (defined HAVE_QMI_INDICATION_LOC_POSITION_REPORT || \
     defined HAVE_QMI_INDICATION_LOC_GNSS_SV_INFO ||    \
     defined HAVE_QMI_INDICATION_LOC_NMEA) &&           \
    defined HAVE_QMI_MESSAGE_LOC_REGISTER_EVENTS

static void monitoring_step_run (void);
static void diagnose_start (void);
static void diagnose_stop (void);


static gboolean
monitoring_timed_out (void)
{
    ctx->timeout_id = 0;
    g_printerr ("error: operation failed: timeout\n");
    operation_shutdown (FALSE);
    return G_SOURCE_REMOVE;
}

static void
monitoring_cancelled (GCancellable *cancellable)
{
    if (diagnose_secs) {
        if (!diagnose_start_pending)
            diagnose_stop ();
        return;
    }

    /* For GET operations, this is a failure */
    if (get_position_report_flag || get_gnss_sv_info_flag) {
        g_printerr ("error: operation failed: cancelled\n");
        operation_shutdown (FALSE);
        return;
    }

    if (monitor_secs) {
        g_print ("MONITOR: cancelled before scheduled completion\n");
        operation_shutdown (TRUE);
        return;
    }

    /* For FOLLOW operations, silently exit */
    if (follow_position_report_flag || follow_gnss_sv_info_flag || follow_nmea_flag) {
        operation_shutdown (TRUE);
        return;
    }

    g_assert_not_reached ();
}

#endif /* HAVE_QMI_INDICATION_LOC_POSITION_REPORT
        * HAVE_QMI_INDICATION_LOC_GNSS_SV_INFO
        * HAVE_QMI_INDICATION_LOC_NMEA */

#if defined HAVE_QMI_INDICATION_LOC_NMEA && defined HAVE_QMI_MESSAGE_LOC_REGISTER_EVENTS

static void
nmea_received (QmiClientLoc               *client,
               QmiIndicationLocNmeaOutput *output)
{
    const gchar *nmea = NULL;

    qmi_indication_loc_nmea_output_get_nmea_string (output, &nmea, NULL);
    if (nmea)
        /* Note: NMEA traces already have an EOL */
        g_print ("%s", nmea);
}

#endif /* HAVE_QMI_INDICATION_LOC_NMEA */

#if defined HAVE_QMI_INDICATION_LOC_GNSS_SV_INFO && defined HAVE_QMI_MESSAGE_LOC_REGISTER_EVENTS

static void
gnss_sv_info_received (QmiClientLoc                     *client,
                       QmiIndicationLocGnssSvInfoOutput *output)
{
    GArray   *satellite_infos = NULL;
    guint     i, num_satellite_infos;
    gboolean  altitude_assumed;

    if (qmi_indication_loc_gnss_sv_info_output_get_altitude_assumed (output, &altitude_assumed, NULL))
        g_print ("[gnss sv info] Altitude assumed: %s\n", altitude_assumed ? "yes" : "no");
    else
        g_print ("[gnss sv info] Altitude assumed: n/a\n");

    if (!qmi_indication_loc_gnss_sv_info_output_get_list (
            output, &satellite_infos, NULL))
        g_print ("SV: satellite list TLV absent\n");
    else if (!satellite_infos || satellite_infos->len == 0)
        g_print ("SV: satellite list present but empty\n");

    num_satellite_infos = satellite_infos ? satellite_infos->len : 0;
    g_print ("[gnss sv info] %d satellites detected:\n", num_satellite_infos);
    for (i = 0; i < num_satellite_infos; i++) {
        QmiIndicationLocGnssSvInfoOutputListElement *element;

        element = &g_array_index (satellite_infos, QmiIndicationLocGnssSvInfoOutputListElement, i);
        g_print ("   [satellite #%u]\n", i);
        g_print ("      system:           %s\n", (element->valid_information & QMI_LOC_SATELLITE_VALID_INFORMATION_SYSTEM) ? qmi_loc_system_get_string (element->system) : "n/a");
        if (element->valid_information & QMI_LOC_SATELLITE_VALID_INFORMATION_GNSS_SATELLITE_ID)
            g_print ("      satellite id:     %u\n", element->gnss_satellite_id);
        else
            g_print ("      satellite id:     n/a\n");
        g_print ("      health status:    %s\n", (element->valid_information & QMI_LOC_SATELLITE_VALID_INFORMATION_HEALTH_STATUS) ? qmi_loc_health_status_get_string (element->health_status) : "n/a");
        g_print ("      satellite status: %s\n", (element->valid_information & QMI_LOC_SATELLITE_VALID_INFORMATION_PROCESS_STATUS) ? qmi_loc_satellite_status_get_string (element->satellite_status) : "n/a");
        g_print ("      navigation data:  %s\n", (element->valid_information & QMI_LOC_SATELLITE_VALID_INFORMATION_SATELLITE_INFO_MASK) ? qmi_loc_navigation_data_get_string (element->navigation_data) : "n/a");

        if (element->valid_information & QMI_LOC_SATELLITE_VALID_INFORMATION_ELEVATION)
            g_print ("      elevation:        %lf\n", (gdouble)element->elevation_degrees);
        else
            g_print ("      elevation:        n/a\n");

        if (element->valid_information & QMI_LOC_SATELLITE_VALID_INFORMATION_AZIMUTH)
            g_print ("      azimuth:          %lf\n", (gdouble)element->azimuth_degrees);
        else
            g_print ("      azimuth:          n/a\n");

        if (element->valid_information & QMI_LOC_SATELLITE_VALID_INFORMATION_SIGNAL_TO_NOISE_RATIO)
            g_print ("      SNR:              %lf\n", (gdouble)element->signal_to_noise_ratio_bhz);
        else
            g_print ("      SNR:              n/a\n");
    }

    /* Terminate GET request */
    if (get_gnss_sv_info_flag)
        operation_shutdown (TRUE);
}

#endif /* HAVE_QMI_INDICATION_LOC_GNSS_SV_INFO */

#if defined HAVE_QMI_INDICATION_LOC_POSITION_REPORT && defined HAVE_QMI_MESSAGE_LOC_REGISTER_EVENTS

static void
position_report_received (QmiClientLoc                         *client,
                          QmiIndicationLocPositionReportOutput *output)
{
    QmiLocSessionStatus status;

    if (!qmi_indication_loc_position_report_output_get_session_status (
            output, &status, NULL)) {
        g_print ("POSITION: session status absent\n");
        return;
    }

    g_print ("POSITION: raw_status=%d status=%s\n",
             (gint) status,
             qmi_loc_session_status_get_string (status));

    if (status == QMI_LOC_SESSION_STATUS_SUCCESS || status == QMI_LOC_SESSION_STATUS_IN_PROGRESS) {
        gdouble auxd;
        gfloat auxf;
        guint8 aux8;
        guint32 aux32;
        guint64 aux64;
        QmiLocReliability reliability;
        QmiLocTechnologyUsed technology;
        QmiLocTimeSource time_source;
        QmiLocSensorDataUsage sensor_data_usage;
        gfloat pdop;
        gfloat hdop;
        gfloat vdop;
        guint16 gps_weeks;
        guint32 gps_time_of_week_milliseconds;
        gboolean auxb;
        GArray *array;

        if (qmi_indication_loc_position_report_output_get_latitude (output, &auxd, NULL))
            g_print ("   latitude:  %lf degrees\n", auxd);
        else
            g_print ("   latitude:  n/a\n");

        if (qmi_indication_loc_position_report_output_get_longitude (output, &auxd, NULL))
            g_print ("   longitude: %lf degrees\n", auxd);
        else
            g_print ("   longitude: n/a\n");

        if (qmi_indication_loc_position_report_output_get_horizontal_uncertainty_circular (output, &auxf, NULL))
            g_print ("   circular horizontal position uncertainty:            %lf meters\n", (gdouble)auxf);
        else
            g_print ("   circular horizontal position uncertainty:            n/a\n");

        if (qmi_indication_loc_position_report_output_get_horizontal_uncertainty_elliptical_minor (output, &auxf, NULL))
            g_print ("   horizontal elliptical uncertainty (semi-minor axis): %lf meters\n", (gdouble)auxf);
        else
            g_print ("   horizontal elliptical uncertainty (semi-minor axis): n/a\n");

        if (qmi_indication_loc_position_report_output_get_horizontal_uncertainty_elliptical_major (output, &auxf, NULL))
            g_print ("   horizontal elliptical uncertainty (semi-major axis): %lf meters\n", (gdouble)auxf);
        else
            g_print ("   horizontal elliptical uncertainty (semi-major axis): n/a\n");

        if (qmi_indication_loc_position_report_output_get_horizontal_uncertainty_elliptical_azimuth (output, &auxf, NULL))
            g_print ("   horizontal elliptical uncertainty azimuth:           %lf meters\n", (gdouble)auxf);
        else
            g_print ("   horizontal elliptical uncertainty azimuth:           n/a\n");

        if (qmi_indication_loc_position_report_output_get_horizontal_confidence (output, &aux8, NULL))
            g_print ("   horizontal confidence: %u%%\n", aux8);
        else
            g_print ("   horizontal confidence: n/a\n");

        if (qmi_indication_loc_position_report_output_get_horizontal_reliability (output, &reliability, NULL))
            g_print ("   horizontal reliability: %s\n", qmi_loc_reliability_get_string (reliability));
        else
            g_print ("   horizontal reliability: n/a\n");

        if (qmi_indication_loc_position_report_output_get_horizontal_speed (output, &auxf, NULL))
            g_print ("   horizontal speed: %lf m/s\n", (gdouble)auxf);
        else
            g_print ("   horizontal speed: n/a\n");

        if (qmi_indication_loc_position_report_output_get_speed_uncertainty (output, &auxf, NULL))
            g_print ("   speed uncertainty: %lf m/s\n", (gdouble)auxf);
        else
            g_print ("   speed uncertainty: n/a\n");

        if (qmi_indication_loc_position_report_output_get_altitude_from_ellipsoid (output, &auxf, NULL))
            g_print ("   altitude w.r.t. ellipsoid: %lf meters\n", (gdouble)auxf);
        else
            g_print ("   altitude w.r.t. ellipsoid: n/a\n");

        if (qmi_indication_loc_position_report_output_get_altitude_from_sealevel (output, &auxf, NULL))
            g_print ("   altitude w.r.t. mean sea level: %lf meters\n", (gdouble)auxf);
        else
            g_print ("   altitude w.r.t. mean sea level: n/a\n");

        if (qmi_indication_loc_position_report_output_get_vertical_uncertainty (output, &auxf, NULL))
            g_print ("   vertical uncertainty: %lf meters\n", (gdouble)auxf);
        else
            g_print ("   vertical uncertainty: n/a\n");

        if (qmi_indication_loc_position_report_output_get_vertical_confidence (output, &aux8, NULL))
            g_print ("   vertical confidence: %u%%\n", aux8);
        else
            g_print ("   vertical confidence: n/a\n");

        if (qmi_indication_loc_position_report_output_get_vertical_reliability (output, &reliability, NULL))
            g_print ("   vertical reliability: %s\n", qmi_loc_reliability_get_string (reliability));
        else
            g_print ("   vertical reliability: n/a\n");

        if (qmi_indication_loc_position_report_output_get_vertical_speed (output, &auxf, NULL))
            g_print ("   vertical speed: %lf m/s\n", (gdouble)auxf);
        else
            g_print ("   vertical speed: n/a\n");

        if (qmi_indication_loc_position_report_output_get_heading (output, &auxf, NULL))
            g_print ("   heading: %lf degrees\n", (gdouble)auxf);
        else
            g_print ("   heading: n/a\n");

        if (qmi_indication_loc_position_report_output_get_heading_uncertainty (output, &auxf, NULL))
            g_print ("   heading uncertainty: %lf meters\n", (gdouble)auxf);
        else
            g_print ("   heading uncertainty: n/a\n");

        if (qmi_indication_loc_position_report_output_get_magnetic_deviation (output, &auxf, NULL))
            g_print ("   magnetic deviation: %lf degrees\n", (gdouble)auxf);
        else
            g_print ("   magnetic deviation: n/a\n");

        if (qmi_indication_loc_position_report_output_get_technology_used (output, &technology, NULL)) {
            g_autofree gchar *technology_str = NULL;

            technology_str = qmi_loc_technology_used_build_string_from_mask (technology);
            g_print ("   technology: %s\n", VALIDATE_MASK_NONE (technology_str));
        } else
            g_print ("   technology: n/a\n");

        if (qmi_indication_loc_position_report_output_get_dop (output, &pdop, &hdop, &vdop, NULL)) {
            g_print ("   position DOP:   %lf\n", (gdouble)pdop);
            g_print ("   horizontal DOP: %lf\n", (gdouble)hdop);
            g_print ("   vertical DOP:   %lf\n", (gdouble)vdop);
        } else {
            g_print ("   position DOP:   n/a\n");
            g_print ("   horizontal DOP: n/a\n");
            g_print ("   vertical DOP:   n/a\n");
        }

        if (qmi_indication_loc_position_report_output_get_utc_timestamp (output, &aux64, NULL))
            g_print ("   UTC timestamp: %" G_GUINT64_FORMAT " ms\n", aux64);
        else
            g_print ("   UTC timestamp: n/a\n");

        if (qmi_indication_loc_position_report_output_get_leap_seconds (output, &aux8, NULL))
            g_print ("   Leap seconds: %u\n", aux8);
        else
            g_print ("   Leap seconds: n/a\n");

        if (qmi_indication_loc_position_report_output_get_gps_date_time (output, &gps_weeks, &gps_time_of_week_milliseconds, NULL))
            g_print ("   GPS time: %u weeks and %ums\n", gps_weeks, gps_time_of_week_milliseconds);
        else
            g_print ("   GPS time: n/a\n");

        if (qmi_indication_loc_position_report_output_get_time_uncertainty (output, &auxf, NULL))
            g_print ("   time uncertainty: %lf ms\n", (gdouble)auxf);
        else
            g_print ("   time uncertainty: n/a\n");

        if (qmi_indication_loc_position_report_output_get_time_source (output, &time_source, NULL))
            g_print ("   time source: %s\n", qmi_loc_time_source_get_string (time_source));
        else
            g_print ("   time source: n/a\n");

        if (qmi_indication_loc_position_report_output_get_sensor_data_usage (output, &sensor_data_usage, NULL)) {
            g_autofree gchar *sensor_data_usage_str = NULL;

            sensor_data_usage_str = qmi_loc_sensor_data_usage_build_string_from_mask (sensor_data_usage);
            g_print ("   sensor data usage: %s\n", VALIDATE_MASK_NONE (sensor_data_usage_str));
        } else
            g_print ("   sensor data usage: n/a\n");

        if (qmi_indication_loc_position_report_output_get_session_fix_count (output, &aux32, NULL))
            g_print ("   Fix count: %u\n", aux32);
        else
            g_print ("   Fix count: n/a\n");

        if (qmi_indication_loc_position_report_output_get_satellites_used (output, &array, NULL)) {
            guint i;

            g_print ("   Satellites used: ");
            for (i = 0; i < array->len; i++) {
                guint16 sv_id;

                /*
                 * - For GPS:     1 to 32
                 * - For SBAS:    33 to 64
                 * - For GLONASS: 65 to 96
                 * - For QZSS:    193 to 197
                 * - For BDS:     201 to 237
                 */
                sv_id = g_array_index (array, guint16, i);
                g_print ("%u%s", sv_id, i == array->len - 1 ? "" : ",");
            }
            g_print ("\n");
        } else
            g_print ("   Satellites used: n/a\n");

        if (qmi_indication_loc_position_report_output_get_altitude_assumed (output, &auxb, NULL))
            g_print ("   Altitude assumed: %s\n", auxb ? "yes" : "no");
        else
            g_print ("   Altitude assumed: n/a\n");

        /* Terminate GET request */
        if (get_position_report_flag)
            operation_shutdown (TRUE);

        return;
    }

    /* Otherwise, treat as error */
    g_printerr ("[position report] error: %s\n", qmi_loc_session_status_get_string (status));
    if (get_position_report_flag)
        operation_shutdown (FALSE);
}

#endif /* HAVE_QMI_INDICATION_LOC_POSITION_REPORT */

#if (defined HAVE_QMI_INDICATION_LOC_POSITION_REPORT || \
     defined HAVE_QMI_INDICATION_LOC_GNSS_SV_INFO ||    \
     defined HAVE_QMI_INDICATION_LOC_NMEA) && \
    defined HAVE_QMI_MESSAGE_LOC_REGISTER_EVENTS

static void
engine_state_received (
    QmiClientLoc *client,
    QmiIndicationLocEngineStateOutput *output)
{
    QmiLocEngineState state;

    (void) client;

    if (qmi_indication_loc_engine_state_output_get_engine_state (
            output, &state, NULL)) {
        g_print ("ENGINE: raw=%d state=%s\n",
                 (gint) state,
                 qmi_loc_engine_state_get_string (state));
    } else {
        g_print ("ENGINE: state TLV absent\n");
    }
}

static gboolean
monitor_timeout (gpointer unused)
{
    (void) unused;
    ctx->timeout_id = 0;
    g_print ("MONITOR: duration completed\n");
    operation_shutdown (TRUE);
    return G_SOURCE_REMOVE;
}

static void
monitoring_step_ongoing (void)
{
#if defined HAVE_QMI_INDICATION_LOC_POSITION_REPORT
    if (get_position_report_flag || follow_position_report_flag)
        ctx->position_report_indication_id = g_signal_connect (ctx->client,
                                                               "position-report",
                                                               G_CALLBACK (position_report_received),
                                                               NULL);
#endif

#if defined HAVE_QMI_INDICATION_LOC_GNSS_SV_INFO
    if (get_gnss_sv_info_flag || follow_gnss_sv_info_flag)
        ctx->gnss_sv_info_indication_id = g_signal_connect (ctx->client,
                                                            "gnss-sv-info",
                                                            G_CALLBACK (gnss_sv_info_received),
                                                            NULL);
#endif

#if defined HAVE_QMI_INDICATION_LOC_NMEA
    if (follow_nmea_flag)
        ctx->nmea_indication_id = g_signal_connect (ctx->client,
                                                    "nmea",
                                                    G_CALLBACK (nmea_received),
                                                    NULL);
#endif

    if (monitor_secs || diagnose_secs)
        ctx->engine_state_indication_id =
            g_signal_connect (
                ctx->client,
                "engine-state",
                G_CALLBACK (engine_state_received),
                NULL);

    g_assert (ctx->engine_state_indication_id ||
              ctx->position_report_indication_id ||
              ctx->gnss_sv_info_indication_id ||
              ctx->nmea_indication_id);

    if (monitor_secs) {
        g_print ("MONITOR: passive monitoring for %d seconds\n",
                 monitor_secs);

        ctx->timeout_id = g_timeout_add_seconds (
            monitor_secs, monitor_timeout, NULL);
    } else if (diagnose_secs)
        diagnose_start ();
}

static void
monitoring_step_setup_timeout (void)
{
    /* User can use Ctrl+C to cancel the monitoring at any time */
    ctx->monitoring_cancel_id =
        g_signal_connect (
            ctx->cancellable,
            "cancelled",
            G_CALLBACK (monitoring_cancelled),
            NULL);

    if (g_cancellable_is_cancelled (ctx->cancellable)) {
        g_printerr ("MONITOR: cancelled before tracking setup\n");
        operation_shutdown (FALSE);
        return;
    }

    /* For non-follow requests, we also setup a timeout */
    if (get_position_report_flag || get_gnss_sv_info_flag)
        ctx->timeout_id = g_timeout_add_seconds (timeout > 0 ? timeout : DEFAULT_LOC_TIMEOUT_SECS,
                                                 (GSourceFunc) monitoring_timed_out,
                                                 NULL);

    /* Go on */
    ctx->monitoring_step++;
    monitoring_step_run ();
}

static void monitoring_step_register_events (void);

static void
register_events_ready (QmiClientLoc *client,
                       GAsyncResult *res)
{
   QmiMessageLocRegisterEventsOutput *output;
   GError                            *error = NULL;

   output = qmi_client_loc_register_events_finish (client, res, &error);
   if (!output) {
        g_printerr ("error: operation failed: %s\n", error->message);
        g_error_free (error);
        operation_shutdown (FALSE);
        return;
   }

    if (!qmi_message_loc_register_events_output_get_result (output, &error)) {
        g_printerr ("error: could not register location tracking events: %s\n", error->message);
        qmi_message_loc_register_events_output_unref (output);
        g_error_free (error);

        if (!optional_events_retried &&
            (engine_debug_flag || time_sync_monitor_flag) &&
            !g_cancellable_is_cancelled (ctx->cancellable)) {
            optional_events_retried = TRUE;
            engine_debug_flag = FALSE;
            time_sync_monitor_flag = FALSE;

            g_print ("MONITOR: retrying without optional debug events\n");
            monitoring_step_register_events ();
            return;
        }

        operation_shutdown (FALSE);
        return;
    }

    g_debug ("Registered location tracking events...");

    /* Go on */
    ctx->monitoring_step++;
    monitoring_step_run ();

    qmi_message_loc_register_events_output_unref (output);
}


static guint64
violet_read_le (const guint8 *p, guint n)
{
    guint64 value = 0;
    guint i;

    for (i = 0; i < n; i++)
        value |= ((guint64) p[i]) << (8 * i);

    return value;
}

static void
violet_decode_sv_measurements (guint8 type,
                               const guint8 *value,
                               gsize length)
{
    guint count, i;
    const guint record_size = 90;

    if (length < 1)
        return;

    count = value[0];

    if (count > (type == 0x1b ? 16 : 8) ||
        length != 1 + count * record_size) {
        g_print ("MEAS_LAYOUT: type=0x%02x "
                 "count=%u length=%" G_GSIZE_FORMAT
                 " unsupported-layout\n",
                 type, count, length);
        return;
    }

    g_print ("MEAS_ARRAY: type=0x%02x count=%u\n",
             type, count);

    for (i = 0; i < count; i++) {
        const guint8 *r = value + 1 + i * record_size;

        g_print ("MEAS_SV: id=%u state=%u "
                 "valid=0x%04x nav=0x%02x "
                 "status_valid=0x%" G_GINT64_MODIFIER "x "
                 "status=0x%" G_GINT64_MODIFIER "x "
                 "cn0_raw=%.1f loss_lock_raw=%u\n",
                 (guint) violet_read_le (r, 2),
                 (guint) violet_read_le (r + 3, 4),
                 (guint) violet_read_le (r + 7, 2),
                 (guint) r[10],
                 violet_read_le (r + 11, 8),
                 violet_read_le (r + 19, 8),
                 violet_read_le (r + 27, 2) / 10.0,
                 (guint) r[60]);
    }
}


static gfloat
violet_read_float_le (const guint8 *value)
{
    guint32 bits = (guint32) violet_read_le (value, 4);
    gfloat result;

    memcpy (&result, &bits, sizeof (result));
    return result;
}

static void
violet_decode_clock_tlv (guint8 type,
                         const guint8 *value,
                         gsize length)
{
    switch (type) {
    case 0x10:
        if (length != 12)
            break;

        g_print ("MEAS_FREQ: drift_mps=%.6f "
                 "unc_mps=%.6f source=%u\n",
                 violet_read_float_le (value),
                 violet_read_float_le (value + 4),
                 (guint) violet_read_le (value + 8, 4));
        return;

    case 0x11:
        if (length != 2)
            break;

        g_print ("MEAS_LEAP: seconds=%u uncertainty=%u\n",
                 (guint) value[0], (guint) value[1]);
        return;

    case 0x12:
    case 0x13:
    case 0x14:
    case 0x15:
    case 0x16:
    case 0x17:
        if (length != 9)
            break;

        g_print ("MEAS_BIAS: type=0x%02x valid=0x%02x "
                 "bias_ms=%.6f unc_ms=%.6f\n",
                 (guint) type,
                 (guint) value[0],
                 violet_read_float_le (value + 1),
                 violet_read_float_le (value + 5));
        return;

    case 0x18:
        if (length != 18)
            break;

        g_print ("MEAS_TIME: system=%u week=%u "
                 "tow_ms=%u bias_ms=%.6f unc_ms=%.6f\n",
                 (guint) violet_read_le (value, 4),
                 (guint) violet_read_le (value + 4, 2),
                 (guint) violet_read_le (value + 6, 4),
                 violet_read_float_le (value + 10),
                 violet_read_float_le (value + 14));
        return;

    case 0x19:
        if (length != 15)
            break;

        g_print ("MEAS_GLO_TIME: four_year=%u day=%u "
                 "tod_ms=%u bias_ms=%.6f unc_ms=%.6f\n",
                 (guint) value[0],
                 (guint) violet_read_le (value + 1, 2),
                 (guint) violet_read_le (value + 3, 4),
                 violet_read_float_le (value + 7),
                 violet_read_float_le (value + 11));
        return;

    case 0x1a:
        if (length != 17)
            break;

        g_print ("MEAS_TIME_EXT: frame_ms=%u rtc_valid=%u "
                 "rtc_ms=%" G_GUINT64_FORMAT " source=%u\n",
                 (guint) violet_read_le (value, 4),
                 (guint) value[4],
                 (guint64) violet_read_le (value + 5, 8),
                 (guint) violet_read_le (value + 13, 4));
        return;

    default:
        return;
    }

    g_print ("MEAS_CLOCK_LAYOUT: type=0x%02x "
             "unexpected_length=%" G_GSIZE_FORMAT "\n",
             (guint) type, length);
}

static void
violet_raw_tlv (guint8 type, const guint8 *value, gsize length, gpointer user_data)
{
    Context *context = user_data;
    GString *hex = g_string_sized_new (length * 2 + 1);
    gsize i;

    context->raw_measurement_tlv_count++;

    violet_decode_clock_tlv (type, value, length);

    switch (type) {
    case 0x1e:
        g_print ("MEAS_SIGNAL_TYPE: length=%"
                 G_GSIZE_FORMAT "\n", length);
        break;

    case 0x1f:
        g_print ("MEAS_INTERFERENCE: length=%"
                 G_GSIZE_FORMAT "\n", length);
        break;

    case 0x3f:
        if (length == 8)
            g_print ("MEAS_JAMMED_SIGNAL: mask=0x%"
                     G_GINT64_MODIFIER "x\n",
                     violet_read_le (value, 8));
        else
            g_print ("MEAS_JAMMED_SIGNAL: unsupported length=%"
                     G_GSIZE_FORMAT "\n", length);
        break;

    case 0x43:
        if (length == 4) {
            guint status = (guint) violet_read_le (value, 4);

            g_print ("MEAS_AGC: status=%u state=%s\n",
                     status,
                     status == 0 ? "no-saturation" :
                     status == 1 ? "maximum-gain-saturation" :
                     status == 2 ? "minimum-gain-saturation" :
                     "unknown");
        } else
            g_print ("MEAS_AGC: unsupported length=%"
                     G_GSIZE_FORMAT "\n", length);
        break;

    default:
        break;
    }


    if (type == 0x1b || type == 0x2e)
        violet_decode_sv_measurements (
            type, value, length);

    if (type == 0x1c && length == 4)
        g_print ("MEAS_CLOCK: reset_count=%u\n",
                 (guint) violet_read_le (value, 4));

    for (i = 0; i < length; i++)
        g_string_append_printf (hex, "%02x", (guint) value[i]);
    g_print ("MEAS_TLV: packet=%" G_GUINT64_FORMAT
             " type=0x%02x len=%" G_GSIZE_FORMAT " hex=%s\n",
             context->raw_measurement_count, (guint) type, length, hex->str);
    g_string_free (hex, TRUE);
}

static void
violet_debug_tlv (guint8 type,
                  const guint8 *value,
                  gsize length,
                  gpointer user_data)
{
    GString *hex = g_string_sized_new (length * 2 + 1);
    gsize i;

    (void) user_data;

    if (type == 0x19 && length == 8) {
        g_print ("DEBUG_JAMMED: mask=0x%"
                 G_GINT64_MODIFIER "x\n",
                 violet_read_le (value, 8));
    }

    if (length == 4) {
        guint32 raw = (guint32) violet_read_le (value, 4);

        switch (type) {
        case 0x16:
            g_print ("DEBUG_OSCILLATOR: raw=%u\n", raw);
            break;

        case 0x17:
            g_print ("DEBUG_RECEIVER_RECOVERY: raw=%u\n", raw);
            break;

        case 0x59:
        case 0x5a:
        case 0x5b:
            g_print ("DEBUG_AGC: band=%s status=%u state=%s\n",
                     type == 0x59 ? "L1" :
                     type == 0x5a ? "L2" : "L5",
                     raw,
                     raw == 0 ? "no-saturation" :
                     raw == 1 ? "maximum-gain-saturation" :
                     raw == 2 ? "minimum-gain-saturation" :
                     "unknown");
            break;

        default:
            break;
        }
    }

    for (i = 0; i < length; i++)
        g_string_append_printf (hex, "%02x", (guint) value[i]);

    g_print ("DEBUG_TLV: type=0x%02x len=%"
             G_GSIZE_FORMAT " hex=%s\n",
             (guint) type, length, hex->str);

    g_string_free (hex, TRUE);
}

static gint64
violet_boottime_us (void)
{
    struct timespec ts;

    if (clock_gettime (CLOCK_BOOTTIME, &ts) != 0)
        return -1;

    return (gint64) ts.tv_sec * G_GINT64_CONSTANT (1000000)
           + ts.tv_nsec / 1000;
}

static guint64 violet_time_sync_count;
static guint32 violet_time_sync_last_counter;
static gboolean violet_time_sync_counter_valid;
static gint64 violet_time_sync_last_counter_us;

static void
violet_time_sync_tlv (guint8 type,
                      const guint8 *value,
                      gsize length,
                      gpointer user_data)
{
    GString *hex = g_string_sized_new (length * 2 + 1);
    gsize i;

    (void) user_data;

    for (i = 0; i < length; i++)
        g_string_append_printf (hex, "%02x", (guint) value[i]);

    g_print ("TIME_SYNC_TLV: request=%" G_GUINT64_FORMAT
             " type=0x%02x len=%" G_GSIZE_FORMAT
             " hex=%s\n",
             violet_time_sync_count,
             (guint) type, length, hex->str);

    g_string_free (hex, TRUE);

    /*
     * Candidate reference-counter layout.
     * Retain raw bytes for protocol verification.
     */
    if (type == 0x01 && length == 4) {
        guint32 counter = (guint32) violet_read_le (value, 4);
        gint64 now = g_get_monotonic_time ();

        g_print ("TIME_SYNC_COUNTER: candidate=%u "
                 "repeated=%u interval_us=%" G_GINT64_FORMAT "\n",
                 counter,
                 (guint) (violet_time_sync_counter_valid &&
                          counter == violet_time_sync_last_counter),
                 violet_time_sync_counter_valid ?
                     now - violet_time_sync_last_counter_us : 0);

        violet_time_sync_last_counter = counter;
        violet_time_sync_last_counter_us = now;
        violet_time_sync_counter_valid = TRUE;
    }
}

static void
violet_raw_indication (QmiDevice *device, QmiMessage *message, gpointer user_data)
{
    Context *context = user_data;

    (void) device;
    guint16 msg_id;

    if (!qmi_message_is_indication (message) ||
        qmi_message_get_service (message) != QMI_SERVICE_LOC ||
        qmi_message_get_client_id (message) !=
            qmi_client_get_cid (QMI_CLIENT (context->client)))
        return;

    msg_id = qmi_message_get_message_id (message);

    if (time_sync_monitor_flag && msg_id == 0x002f) {
        violet_time_sync_count++;

        g_print ("TIME_SYNC_REQUEST: request=%"
                 G_GUINT64_FORMAT
                 " monotonic_us=%" G_GINT64_FORMAT
                 " boottime_us=%" G_GINT64_FORMAT
                 " utc_us=%" G_GINT64_FORMAT
                 " cid=%u msg=0x%04x\n",
                 violet_time_sync_count,
                 g_get_monotonic_time (),
                 violet_boottime_us (),
                 g_get_real_time (),
                 (guint) qmi_message_get_client_id (message),
                 (guint) msg_id);

        qmi_message_foreach_raw_tlv (
            message, violet_time_sync_tlv, NULL);
        return;
    }

    if (engine_debug_flag && msg_id == 0x00e6) {
        g_print ("ENGINE_DEBUG: monotonic_us=%"
                 G_GINT64_FORMAT "\n",
                 g_get_monotonic_time ());

        qmi_message_foreach_raw_tlv (
            message, violet_debug_tlv, NULL);
        return;
    }

    if (assistance_requests_flag &&
        (msg_id == 0x0028 ||
         msg_id == 0x0029 ||
         msg_id == 0x002a)) {
        g_print ("ASSISTANCE_REQUEST: type=%s msg=0x%04x\n",
                 msg_id == 0x0028 ? "UTC_TIME" :
                 msg_id == 0x0029 ? "XTRA" : "POSITION",
                 msg_id);
        return;
    }

    if (!raw_measurements_flag ||
        msg_id != VIOLET_MEASUREMENT_IND)
        return;

    context->raw_measurement_count++;
    g_print ("MEAS_RAW: packet=%" G_GUINT64_FORMAT
             " monotonic_us=%" G_GINT64_FORMAT
             " utc_us=%" G_GINT64_FORMAT " cid=%u msg=0x%04x\n",
             context->raw_measurement_count, g_get_monotonic_time (),
             g_get_real_time (),
             (guint) qmi_message_get_client_id (message),
             (guint) qmi_message_get_message_id (message));
    qmi_message_foreach_raw_tlv (message, violet_raw_tlv, context);
}

static void
monitoring_step_register_events (void)
{
    QmiMessageLocRegisterEventsInput *re_input;
    QmiLocEventRegistrationFlag       indication_mask = 0;

    /* Configure events to enable */

    if (get_position_report_flag || follow_position_report_flag)
        indication_mask |= QMI_LOC_EVENT_REGISTRATION_FLAG_POSITION_REPORT;

    if (get_gnss_sv_info_flag || follow_gnss_sv_info_flag)
        indication_mask |= QMI_LOC_EVENT_REGISTRATION_FLAG_GNSS_SATELLITE_INFO;

    if (follow_nmea_flag)
        indication_mask |= QMI_LOC_EVENT_REGISTRATION_FLAG_NMEA;

    if (monitor_secs || diagnose_secs)
        indication_mask |=
            QMI_LOC_EVENT_REGISTRATION_FLAG_ENGINE_STATE;

    if (assistance_requests_flag)
        indication_mask |=
            (QmiLocEventRegistrationFlag) VIOLET_ASSISTANCE_MASK;

    if (raw_measurements_flag)
        indication_mask |=
            (QmiLocEventRegistrationFlag) VIOLET_MEASUREMENT_MASK;

    if (time_sync_monitor_flag)
        indication_mask |=
            (QmiLocEventRegistrationFlag) VIOLET_TIME_SYNC_MASK;

    if (engine_debug_flag)
        indication_mask |=
            (QmiLocEventRegistrationFlag) VIOLET_ENGINE_DEBUG_MASK;

    if (!ctx->raw_indication_id &&
        (raw_measurements_flag || assistance_requests_flag ||
         time_sync_monitor_flag || engine_debug_flag)) {
        ctx->raw_indication_id = g_signal_connect (
            ctx->device, QMI_DEVICE_SIGNAL_INDICATION,
            G_CALLBACK (violet_raw_indication), ctx);
    }
    g_print ("MONITOR: requested event mask=0x%" G_GINT64_MODIFIER "x\n",
             (guint64) indication_mask);
    g_assert (indication_mask);

    re_input = qmi_message_loc_register_events_input_new ();
    qmi_message_loc_register_events_input_set_event_registration_mask (
        re_input, indication_mask, NULL);
    qmi_client_loc_register_events (ctx->client,
                                    re_input,
                                    10,
                                    ctx->cancellable,
                                    (GAsyncReadyCallback) register_events_ready,
                                    NULL);
    qmi_message_loc_register_events_input_unref (re_input);
}

static void
monitoring_step_run (void)
{
    switch (ctx->monitoring_step) {
    case MONITORING_STEP_FIRST:
        ctx->monitoring_step++;
        /* fall through */

    case MONITORING_STEP_REGISTER_EVENTS:
        monitoring_step_register_events ();
        return;

    case MONITORING_STEP_SETUP_TIMEOUT:
        monitoring_step_setup_timeout ();
        return;

    case MONITORING_STEP_ONGOING:
        monitoring_step_ongoing ();
        return;

    default:
        g_assert_not_reached();
    }
}

#endif /* HAVE_QMI_INDICATION_LOC_POSITION_REPORT
        * HAVE_QMI_INDICATION_LOC_GNSS_SV_INFO
        * HAVE_QMI_INDICATION_LOC_NMEA */

#if defined HAVE_QMI_MESSAGE_LOC_DELETE_ASSISTANCE_DATA

static gboolean
delete_assistance_data_timed_out (void)
{
    ctx->timeout_id = 0;
    g_printerr ("error: operation failed: timeout\n");
    operation_shutdown (FALSE);
    return G_SOURCE_REMOVE;
}

static void
delete_assistance_data_received (QmiClientLoc                               *client,
                                 QmiIndicationLocDeleteAssistanceDataOutput *output)
{
    QmiLocIndicationStatus  status;
    GError                 *error = NULL;

    if (!qmi_indication_loc_delete_assistance_data_output_get_indication_status (output, &status, &error)) {
        g_printerr ("error: couldn't delete assistance data: %s\n", error->message);
        g_error_free (error);
        operation_shutdown (FALSE);
        return;
    }

    g_print ("Successfully deleted assistance data\n");
    operation_shutdown (TRUE);
}

static void
delete_assistance_data_ready (QmiClientLoc *client,
                              GAsyncResult *res)
{
    QmiMessageLocDeleteAssistanceDataOutput *output;
    GError                                  *error = NULL;

    output = qmi_client_loc_delete_assistance_data_finish (client, res, &error);
    if (!output) {
        g_printerr ("error: operation failed: %s\n", error->message);
        g_error_free (error);
        operation_shutdown (FALSE);
        return;
    }

    if (!qmi_message_loc_delete_assistance_data_output_get_result (output, &error)) {
        g_printerr ("error: could not delete assistance data: %s\n", error->message);
        qmi_message_loc_delete_assistance_data_output_unref (output);
        g_error_free (error);
        operation_shutdown (FALSE);
        return;
    }

    /* Wait for response asynchronously */
    ctx->timeout_id = g_timeout_add_seconds (timeout > 0 ? timeout : DEFAULT_LOC_TIMEOUT_SECS,
                                             (GSourceFunc) delete_assistance_data_timed_out,
                                             NULL);

    ctx->delete_assistance_data_indication_id = g_signal_connect (ctx->client,
                                                                  "delete-assistance-data",
                                                                  G_CALLBACK (delete_assistance_data_received),
                                                                  NULL);

    qmi_message_loc_delete_assistance_data_output_unref (output);
}

#endif /* HAVE_QMI_MESSAGE_LOC_DELETE_ASSISTANCE_DATA */

#if defined HAVE_QMI_MESSAGE_LOC_GET_NMEA_TYPES

static gboolean
get_nmea_types_timed_out (void)
{
    ctx->timeout_id = 0;
    g_printerr ("error: operation failed: timeout\n");
    operation_shutdown (FALSE);
    return G_SOURCE_REMOVE;
}

static void
get_nmea_types_received (QmiClientLoc                       *client,
                         QmiIndicationLocGetNmeaTypesOutput *output)
{
    QmiLocIndicationStatus  status;
    QmiLocNmeaType          nmea_types_mask;
    g_autoptr(GError)       error = NULL;
    g_autofree gchar       *nmea_types_str = NULL;

    if (!qmi_indication_loc_get_nmea_types_output_get_indication_status (output, &status, &error)) {
        g_printerr ("error: couldn't get NMEA types: %s\n", error->message);
        operation_shutdown (FALSE);
        return;
    }

    if (!qmi_indication_loc_get_nmea_types_output_get_nmea_types (output, &nmea_types_mask, NULL)) {
        g_printerr ("error: couldn't get NMEA types: missing\n");
        operation_shutdown (FALSE);
        return;
    }

    nmea_types_str = qmi_loc_nmea_type_build_string_from_mask (nmea_types_mask);
    g_print ("Successfully retrieved NMEA types: %s\n", VALIDATE_MASK_NONE (nmea_types_str));
    operation_shutdown (TRUE);
}

static void
get_nmea_types_ready (QmiClientLoc *client,
                      GAsyncResult *res)
{
    g_autoptr(QmiMessageLocGetNmeaTypesOutput) output = NULL;
    g_autoptr(GError)                          error = NULL;

    output = qmi_client_loc_get_nmea_types_finish (client, res, &error);
    if (!output) {
        g_printerr ("error: operation failed: %s\n", error->message);
        operation_shutdown (FALSE);
        return;
    }

    if (!qmi_message_loc_get_nmea_types_output_get_result (output, &error)) {
        g_printerr ("error: could not get NMEA types: %s\n", error->message);
        operation_shutdown (FALSE);
        return;
    }

    /* Wait for response asynchronously */
    ctx->timeout_id = g_timeout_add_seconds (timeout > 0 ? timeout : DEFAULT_LOC_TIMEOUT_SECS,
                                             (GSourceFunc) get_nmea_types_timed_out,
                                             NULL);

    ctx->get_nmea_types_indication_id = g_signal_connect (ctx->client,
                                                          "get-nmea-types",
                                                          G_CALLBACK (get_nmea_types_received),
                                                          NULL);
}

#endif /* HAVE_QMI_MESSAGE_LOC_GET_NMEA_TYPES */

#if defined HAVE_QMI_MESSAGE_LOC_SET_NMEA_TYPES

static gboolean
set_nmea_types_timed_out (void)
{
    ctx->timeout_id = 0;
    g_printerr ("error: operation failed: timeout\n");
    operation_shutdown (FALSE);
    return G_SOURCE_REMOVE;
}

static void
set_nmea_types_received (QmiClientLoc                       *client,
                         QmiIndicationLocSetNmeaTypesOutput *output)
{
    QmiLocIndicationStatus status;
    g_autoptr(GError)      error = NULL;

    if (!qmi_indication_loc_set_nmea_types_output_get_indication_status (output, &status, &error)) {
        g_printerr ("error: couldn't set NMEA types: %s\n", error->message);
        operation_shutdown (FALSE);
        return;
    }

    g_print ("Successfully set NMEA types\n");
    operation_shutdown (TRUE);
}

static void
set_nmea_types_ready (QmiClientLoc *client,
                      GAsyncResult *res)
{
    g_autoptr(QmiMessageLocSetNmeaTypesOutput) output = NULL;
    g_autoptr(GError)                          error = NULL;

    output = qmi_client_loc_set_nmea_types_finish (client, res, &error);
    if (!output) {
        g_printerr ("error: operation failed: %s\n", error->message);
        operation_shutdown (FALSE);
        return;
    }

    if (!qmi_message_loc_set_nmea_types_output_get_result (output, &error)) {
        g_printerr ("error: could not set NMEA types: %s\n", error->message);
        operation_shutdown (FALSE);
        return;
    }

    /* Wait for response asynchronously */
    ctx->timeout_id = g_timeout_add_seconds (timeout > 0 ? timeout : DEFAULT_LOC_TIMEOUT_SECS,
                                             (GSourceFunc) set_nmea_types_timed_out,
                                             NULL);

    ctx->set_nmea_types_indication_id = g_signal_connect (ctx->client,
                                                          "set-nmea-types",
                                                          G_CALLBACK (set_nmea_types_received),
                                                          NULL);
}

static QmiMessageLocSetNmeaTypesInput *
set_nmea_types_input_create (const gchar *str)
{
    g_autoptr(QmiMessageLocSetNmeaTypesInput) input = NULL;
    g_autoptr(GError)                         error = NULL;
    QmiLocNmeaType                            nmea_type_mask;

    if (!qmicli_read_loc_nmea_type_from_string (str, &nmea_type_mask)) {
        g_printerr ("error: couldn't parse input string as NMEA types: '%s'\n", str);
        return NULL;
    }

    input = qmi_message_loc_set_nmea_types_input_new ();
    if (!qmi_message_loc_set_nmea_types_input_set_nmea_types (input, nmea_type_mask, &error)) {
        g_printerr ("error: couldn't create input data bundle: '%s'\n", error->message);
        return NULL;
    }

    return g_steal_pointer (&input);
}

#endif /* HAVE_QMI_MESSAGE_LOC_SET_NMEA_TYPES */

#if defined HAVE_QMI_MESSAGE_LOC_GET_OPERATION_MODE

static gboolean
get_operation_mode_timed_out (void)
{
    ctx->timeout_id = 0;
    g_printerr ("error: operation failed: timeout\n");
    operation_shutdown (FALSE);
    return G_SOURCE_REMOVE;
}

static void
get_operation_mode_received (QmiClientLoc                           *client,
                             QmiIndicationLocGetOperationModeOutput *output)
{
    QmiLocIndicationStatus  status;
    QmiLocOperationMode     operation_mode;
    g_autoptr(GError)       error = NULL;

    if (!qmi_indication_loc_get_operation_mode_output_get_indication_status (output, &status, &error)) {
        g_printerr ("error: couldn't get operation mode %s\n", error->message);
        operation_shutdown (FALSE);
        return;
    }

    if (!qmi_indication_loc_get_operation_mode_output_get_operation_mode (output, &operation_mode, NULL)) {
        g_printerr ("error: couldn't get operation mode: missing\n");
        operation_shutdown (FALSE);
        return;
    }

    g_print ("Successfully retrieved operation mode: %s\n", qmi_loc_operation_mode_get_string (operation_mode));
    operation_shutdown (TRUE);
}

static void
get_operation_mode_ready (QmiClientLoc *client,
                          GAsyncResult *res)
{
    g_autoptr(QmiMessageLocGetOperationModeOutput) output = NULL;
    g_autoptr(GError)                              error = NULL;

    output = qmi_client_loc_get_operation_mode_finish (client, res, &error);
    if (!output) {
        g_printerr ("error: operation failed: %s\n", error->message);
        operation_shutdown (FALSE);
        return;
    }

    if (!qmi_message_loc_get_operation_mode_output_get_result (output, &error)) {
        g_printerr ("error: could not get operation mode: %s\n", error->message);
        operation_shutdown (FALSE);
        return;
    }

    /* Wait for response asynchronously */
    ctx->timeout_id = g_timeout_add_seconds (timeout > 0 ? timeout : DEFAULT_LOC_TIMEOUT_SECS,
                                             (GSourceFunc) get_operation_mode_timed_out,
                                             NULL);

    ctx->get_operation_mode_indication_id = g_signal_connect (ctx->client,
                                                              "get-operation-mode",
                                                              G_CALLBACK (get_operation_mode_received),
                                                              NULL);
}
#endif /* HAVE_QMI_MESSAGE_LOC_GET_OPERATION_MODE */

#if defined HAVE_QMI_MESSAGE_LOC_SET_OPERATION_MODE

static gboolean
set_operation_mode_timed_out (void)
{
    ctx->timeout_id = 0;
    g_printerr ("error: operation failed: timeout\n");
    operation_shutdown (FALSE);
    return G_SOURCE_REMOVE;
}

static void
set_operation_mode_complete (void)
{
    if (!ctx->mode_response_ok ||
        !ctx->mode_indication_seen)
        return;

    if (ctx->mode_indication_ok)
        g_print ("Successfully set operation mode\n");

    operation_shutdown (ctx->mode_indication_ok);
}

static void
set_operation_mode_received (
    QmiClientLoc *client,
    QmiIndicationLocSetOperationModeOutput *output)
{
    QmiLocIndicationStatus status;
    g_autoptr(GError) error = NULL;

    if (ctx->mode_indication_seen)
        return;

    ctx->mode_indication_seen = TRUE;

    if (!qmi_indication_loc_set_operation_mode_output_get_indication_status (
            output, &status, &error)) {
        g_printerr ("error: couldn't set operation mode: %s\n",
                    error ? error->message : "unknown");
        ctx->mode_indication_ok = FALSE;
    } else {
        ctx->mode_indication_ok =
            (status == QMI_LOC_INDICATION_STATUS_SUCCESS);

        if (!ctx->mode_indication_ok)
            g_printerr ("error: modem rejected operation mode: status=%u\n",
                        (guint) status);
    }

    set_operation_mode_complete ();
}

static void
set_operation_mode_ready (
    QmiClientLoc *client,
    GAsyncResult *res)
{
    g_autoptr(QmiMessageLocSetOperationModeOutput) output = NULL;
    g_autoptr(GError) error = NULL;

    output = qmi_client_loc_set_operation_mode_finish (
        client, res, &error);

    if (!output ||
        !qmi_message_loc_set_operation_mode_output_get_result (
            output, &error)) {
        g_printerr ("error: operation mode request failed: %s\n",
                    error ? error->message : "unknown");
        operation_shutdown (FALSE);
        return;
    }

    ctx->mode_response_ok = TRUE;

    if (!ctx->mode_indication_seen)
        ctx->timeout_id = g_timeout_add_seconds (
            timeout > 0 ? timeout : DEFAULT_LOC_TIMEOUT_SECS,
            (GSourceFunc) set_operation_mode_timed_out,
            NULL);

    set_operation_mode_complete ();
}

static QmiMessageLocSetOperationModeInput *
set_operation_mode_input_create (const gchar *str)
{
    g_autoptr(QmiMessageLocSetOperationModeInput) input = NULL;
    g_autoptr(GError)                             error = NULL;
    QmiLocOperationMode                           operation_mode;

    if (!qmicli_read_loc_operation_mode_from_string (str, &operation_mode))
        return NULL;

    input = qmi_message_loc_set_operation_mode_input_new ();
    if (!qmi_message_loc_set_operation_mode_input_set_operation_mode (input, operation_mode, &error)) {
        g_printerr ("error: couldn't create input data bundle: '%s'\n", error->message);
        return NULL;
    }

    return g_steal_pointer (&input);
}

#endif /* HAVE_QMI_MESSAGE_LOC_SET_OPERATION_MODE */

#if defined HAVE_QMI_MESSAGE_LOC_GET_ENGINE_LOCK

static gboolean
get_engine_lock_timed_out (void)
{
    ctx->timeout_id = 0;
    g_printerr ("error: operation failed: timeout\n");
    operation_shutdown (FALSE);
    return G_SOURCE_REMOVE;
}

static void
get_engine_lock_received (QmiClientLoc                        *client,
                          QmiIndicationLocGetEngineLockOutput *output)
{
    QmiLocIndicationStatus  status;
    QmiLocLockType          type;
    g_autoptr(GError)       error = NULL;

    if (!qmi_indication_loc_get_engine_lock_output_get_indication_status (output, &status, &error)) {
        g_printerr ("error: couldn't get engine lock %s\n", error->message);
        operation_shutdown (FALSE);
        return;
    }

    if (!qmi_indication_loc_get_engine_lock_output_get_lock_type (output, &type, NULL)) {
        g_printerr ("error: couldn't get engine lock: missing\n");
        operation_shutdown (FALSE);
        return;
    }

    g_print ("Successfully retrieved engine lock: %s\n", qmi_loc_lock_type_get_string (type));
    operation_shutdown (TRUE);
}

static void
get_engine_lock_ready (QmiClientLoc *client,
                       GAsyncResult *res)
{
    g_autoptr(QmiMessageLocGetEngineLockOutput) output = NULL;
    g_autoptr(GError)                           error = NULL;

    output = qmi_client_loc_get_engine_lock_finish (client, res, &error);
    if (!output) {
        g_printerr ("error: operation failed: %s\n", error->message);
        operation_shutdown (FALSE);
        return;
    }

    if (!qmi_message_loc_get_engine_lock_output_get_result (output, &error)) {
        g_printerr ("error: could not get engine lock: %s\n", error->message);
        operation_shutdown (FALSE);
        return;
    }

    /* Wait for response asynchronously */
    ctx->timeout_id = g_timeout_add_seconds (timeout > 0 ? timeout : DEFAULT_LOC_TIMEOUT_SECS,
                                             (GSourceFunc) get_engine_lock_timed_out,
                                             NULL);

    ctx->get_engine_lock_indication_id = g_signal_connect (ctx->client,
                                                           "get-engine-lock",
                                                           G_CALLBACK (get_engine_lock_received),
                                                           NULL);
}
#endif /* HAVE_QMI_MESSAGE_LOC_GET_ENGINE_LOCK */

#if defined HAVE_QMI_MESSAGE_LOC_SET_ENGINE_LOCK

static gboolean
set_engine_lock_timed_out (void)
{
    ctx->timeout_id = 0;
    g_printerr ("error: operation failed: timeout\n");
    operation_shutdown (FALSE);
    return G_SOURCE_REMOVE;
}

static void
set_engine_lock_received (QmiClientLoc                        *client,
                          QmiIndicationLocSetEngineLockOutput *output)
{
    QmiLocIndicationStatus status;
    g_autoptr(GError)      error = NULL;

    if (!qmi_indication_loc_set_engine_lock_output_get_indication_status (output, &status, &error)) {
        g_printerr ("error: couldn't set engine lock: %s\n", error->message);
        operation_shutdown (FALSE);
        return;
    }

    g_print ("Successfully set engine lock\n");
    operation_shutdown (TRUE);
}

static void
set_engine_lock_ready (QmiClientLoc *client,
                          GAsyncResult *res)
{
    g_autoptr(QmiMessageLocSetEngineLockOutput) output = NULL;
    g_autoptr(GError)                           error = NULL;

    output = qmi_client_loc_set_engine_lock_finish (client, res, &error);
    if (!output) {
        g_printerr ("error: operation failed: %s\n", error->message);
        operation_shutdown (FALSE);
        return;
    }

    if (!qmi_message_loc_set_engine_lock_output_get_result (output, &error)) {
        g_printerr ("error: could not set engine lock: %s\n", error->message);
        operation_shutdown (FALSE);
        return;
    }

    /* Wait for response asynchronously */
    ctx->timeout_id = g_timeout_add_seconds (timeout > 0 ? timeout : DEFAULT_LOC_TIMEOUT_SECS,
                                             (GSourceFunc) set_engine_lock_timed_out,
                                             NULL);

    ctx->set_engine_lock_indication_id = g_signal_connect (ctx->client,
                                                           "set-engine-lock",
                                                           G_CALLBACK (set_engine_lock_received),
                                                           NULL);
}

static QmiMessageLocSetEngineLockInput *
set_engine_lock_input_create (const gchar *str)
{
    g_autoptr(QmiMessageLocSetEngineLockInput) input = NULL;
    g_autoptr(GError)                          error = NULL;
    QmiLocLockType                             type;

    if (!qmicli_read_loc_lock_type_from_string (str, &type))
        return NULL;

    input = qmi_message_loc_set_engine_lock_input_new ();
    if (!qmi_message_loc_set_engine_lock_input_set_lock_type (input, type, &error)) {
        g_printerr ("error: couldn't create input data bundle: '%s'\n", error->message);
        return NULL;
    }

    return g_steal_pointer (&input);
}

#endif /* HAVE_QMI_MESSAGE_LOC_SET_ENGINE_LOCK */

#if defined HAVE_QMI_MESSAGE_LOC_STOP

static void
stop_ready (QmiClientLoc *client,
            GAsyncResult *res)
{
    QmiMessageLocStopOutput *output;
    GError                  *error = NULL;

    output = qmi_client_loc_stop_finish (client, res, &error);
    if (!output) {
        g_printerr ("error: operation failed: %s\n", error->message);
        g_error_free (error);
        operation_shutdown (FALSE);
        return;
    }

    if (!qmi_message_loc_stop_output_get_result (output, &error)) {
        g_printerr ("error: could not stop location tracking: %s\n", error->message);
        qmi_message_loc_stop_output_unref (output);
        g_error_free (error);
        operation_shutdown (FALSE);
        return;
    }

    g_print ("[%s] Successfully stopped location tracking (session id %u)\n",
             qmi_device_get_path_display (ctx->device), session_id);

    qmi_message_loc_stop_output_unref (output);
    operation_shutdown (TRUE);
}

#endif /* HAVE_QMI_MESSAGE_LOC_STOP */

#if defined HAVE_QMI_MESSAGE_LOC_START

static void
start_ready (QmiClientLoc *client,
             GAsyncResult *res)
{
    QmiMessageLocStartOutput *output;
    GError                   *error = NULL;

    output = qmi_client_loc_start_finish (client, res, &error);
    if (!output) {
        g_printerr ("error: operation failed: %s\n", error->message);
        g_error_free (error);
        operation_shutdown (FALSE);
        return;
    }

    if (!qmi_message_loc_start_output_get_result (output, &error)) {
        g_printerr ("error: could not start location tracking: %s\n", error->message);
        qmi_message_loc_start_output_unref (output);
        g_error_free (error);
        operation_shutdown (FALSE);
        return;
    }

    g_print ("[%s] Successfully started location tracking (session id %u)\n",
             qmi_device_get_path_display (ctx->device), session_id);

    qmi_message_loc_start_output_unref (output);
    operation_shutdown (TRUE);
}

#endif /* HAVE_QMI_MESSAGE_LOC_START */


static void
diagnose_stop_ready (QmiClientLoc *client,
                     GAsyncResult *res)
{
    QmiMessageLocStopOutput *output;
    GError *error = NULL;
    gboolean ok;

    output = qmi_client_loc_stop_finish (client, res, &error);
    ok = output &&
         qmi_message_loc_stop_output_get_result (output, &error);

    if (ok)
        g_print ("DIAG: tracking stopped\n");
    else
        g_printerr ("DIAG: stop failed: %s\n",
                    error ? error->message : "unknown");

    if (output)
        qmi_message_loc_stop_output_unref (output);

    g_clear_error (&error);
    operation_shutdown (ok && !diagnose_start_failed);
}

static void
diagnose_stop (void)
{
    QmiMessageLocStopInput *input;

    if (diagnose_stopping)
        return;

    diagnose_stopping = TRUE;

    if (ctx->timeout_id) {
        g_source_remove (ctx->timeout_id);
        ctx->timeout_id = 0;
    }

    g_print ("DIAG: stopping session %u\n", session_id);

    input = qmi_message_loc_stop_input_new ();
    qmi_message_loc_stop_input_set_session_id (
        input, (guint8) session_id, NULL);

    qmi_client_loc_stop (
        ctx->client, input, 10, NULL,
        (GAsyncReadyCallback) diagnose_stop_ready, NULL);

    qmi_message_loc_stop_input_unref (input);
}

static gboolean
diagnose_timeout (gpointer unused)
{
    ctx->timeout_id = 0;
    diagnose_stop ();
    return G_SOURCE_REMOVE;
}

static void
diagnose_start_ready (QmiClientLoc *client,
                      GAsyncResult *res)
{
    QmiMessageLocStartOutput *output;
    GError *error = NULL;
    gboolean ok;
    gboolean response_received;

    diagnose_start_pending = FALSE;

    output = qmi_client_loc_start_finish (client, res, &error);
    response_received = (output != NULL);
    ok = output &&
         qmi_message_loc_start_output_get_result (output, &error);

    if (output)
        qmi_message_loc_start_output_unref (output);

    if (!ok) {
        diagnose_start_failed = TRUE;
        g_printerr ("DIAG: start failed: %s\n",
                    error ? error->message : "unknown");
        g_clear_error (&error);

        if (response_received) {
            g_print ("DIAG: start rejected; no stop required\n");
            operation_shutdown (FALSE);
        } else {
            g_print ("DIAG: start outcome uncertain; attempting cleanup\n");
            diagnose_stop ();
        }
        return;
    }

    g_print ("DIAG: tracking started, session=%u duration=%d\n",
             session_id, diagnose_secs);

    if (g_cancellable_is_cancelled (ctx->cancellable)) {
        diagnose_stop ();
        return;
    }

    ctx->timeout_id = g_timeout_add_seconds (
        diagnose_secs, diagnose_timeout, NULL);
}

static void
diagnose_start (void)
{
    QmiMessageLocStartInput *input;

    diagnose_start_pending = TRUE;

    input = qmi_message_loc_start_input_new ();

    qmi_message_loc_start_input_set_session_id (
        input, (guint8) session_id, NULL);

    qmi_message_loc_start_input_set_intermediate_report_state (
        input, QMI_LOC_INTERMEDIATE_REPORT_STATE_ENABLE, NULL);

    qmi_message_loc_start_input_set_minimum_interval_between_position_reports (
        input, 1000, NULL);

    qmi_message_loc_start_input_set_fix_recurrence_type (
        input, QMI_LOC_FIX_RECURRENCE_TYPE_REQUEST_PERIODIC_FIXES, NULL);

    if (power_mode == 1) {
        GError *error = NULL;

        if (!qmi_message_loc_start_input_set_power_mode (
                input, 1, 0, &error)) {
            g_printerr ("DIAG: power mode setup failed: %s\n",
                        error ? error->message : "unknown");
            g_clear_error (&error);
            qmi_message_loc_start_input_unref (input);
            diagnose_start_pending = FALSE;
            operation_shutdown (FALSE);
            return;
        }

        g_print ("DIAG: requesting M1 full power\n");
    }

    g_print ("DIAG: starting GNSS on persistent client\n");

    qmi_client_loc_start (
        ctx->client, input, 10, NULL,
        (GAsyncReadyCallback) diagnose_start_ready, NULL);

    qmi_message_loc_start_input_unref (input);
}


static void
violet_xtra_validity_complete (void)
{
    if (ctx->xtra_response_ok &&
        ctx->xtra_indication_seen)
        operation_shutdown (ctx->xtra_indication_ok);
}

static gboolean
violet_xtra_validity_timeout (gpointer unused)
{
    ctx->timeout_id = 0;
    g_printerr ("XTRA_VALIDITY: indication timeout\n");
    operation_shutdown (FALSE);
    return G_SOURCE_REMOVE;
}

static void
violet_xtra_validity_received (
    QmiClientLoc *client,
    QmiIndicationLocGetPredictedOrbitsDataValidityOutput *output)
{
    QmiLocIndicationStatus status;
    guint64 start = 0;
    guint16 hours = 0;
    guint64 now, end;
    GError *error = NULL;

    ctx->xtra_indication_seen = TRUE;
    ctx->xtra_indication_ok = FALSE;

    if (!qmi_indication_loc_get_predicted_orbits_data_validity_output_get_indication_status (
            output, &status, &error)) {
        g_printerr ("XTRA_VALIDITY: missing status: %s\n",
                    error ? error->message : "unknown");
        g_clear_error (&error);
        violet_xtra_validity_complete ();
        return;
    }

    g_print ("XTRA_VALIDITY: modem_status=%u\n",
             (guint) status);

    if (status != 0) {
        violet_xtra_validity_complete ();
        return;
    }

    if (!qmi_indication_loc_get_predicted_orbits_data_validity_output_get_validity_info (
            output, &start, &hours, &error)) {
        g_printerr ("XTRA_VALIDITY: validity TLV absent\n");
        g_clear_error (&error);
        violet_xtra_validity_complete ();
        return;
    }

    now = (guint64) (g_get_real_time () / G_USEC_PER_SEC);

    if (start > G_MAXUINT64 - ((guint64) hours * 3600)) {
        g_printerr ("XTRA_VALIDITY: invalid timestamp\n");
        violet_xtra_validity_complete ();
        return;
    }

    end = start + ((guint64) hours * 3600);

    g_print ("XTRA_VALIDITY: start=%" G_GUINT64_FORMAT
             " duration_hours=%u"
             " expiry=%" G_GUINT64_FORMAT
             " now=%" G_GUINT64_FORMAT "\n",
             start, (guint) hours, end, now);

    g_print ("XTRA_VALIDITY: state=%s\n",
             hours == 0 ? "empty" :
             now < start ? "not-yet-valid" :
             now >= end ? "expired" : "valid");

    ctx->xtra_indication_ok = TRUE;
    violet_xtra_validity_complete ();
}

static void
violet_xtra_validity_ready (
    QmiClientLoc *client,
    GAsyncResult *res)
{
    QmiMessageLocGetPredictedOrbitsDataValidityOutput *output;
    GError *error = NULL;
    gboolean ok;

    output =
        qmi_client_loc_get_predicted_orbits_data_validity_finish (
            client, res, &error);

    ok = output &&
        qmi_message_loc_get_predicted_orbits_data_validity_output_get_result (
            output, &error);

    if (output)
        qmi_message_loc_get_predicted_orbits_data_validity_output_unref (
            output);

    if (!ok) {
        g_printerr ("XTRA_VALIDITY: request failed: %s\n",
                    error ? error->message : "unknown");
        g_clear_error (&error);
        operation_shutdown (FALSE);
        return;
    }

    ctx->xtra_response_ok = TRUE;

    if (!ctx->xtra_indication_seen)
        ctx->timeout_id = g_timeout_add_seconds (
            30, violet_xtra_validity_timeout, NULL);

    violet_xtra_validity_complete ();
}

static void
violet_xtra_validity_start (void)
{
    ctx->xtra_validity_indication_id =
        g_signal_connect (
            ctx->client,
            "get-predicted-orbits-data-validity",
            G_CALLBACK (violet_xtra_validity_received),
            NULL);

    qmi_client_loc_get_predicted_orbits_data_validity (
        ctx->client, NULL, 10,
        ctx->cancellable,
        (GAsyncReadyCallback) violet_xtra_validity_ready,
        NULL);
}


static void violet_xtra_send_part (void);

static void
violet_assistance_complete (void)
{
    if (!ctx->xtra_response_ok ||
        !ctx->xtra_indication_seen)
        return;

    if (ctx->timeout_id) {
        g_source_remove (ctx->timeout_id);
        ctx->timeout_id = 0;
    }

    if (!ctx->xtra_indication_ok) {
        operation_shutdown (FALSE);
        return;
    }

    if (inject_xtra_file &&
        ctx->xtra_part < ctx->xtra_total_parts) {
        ctx->xtra_part++;
        violet_xtra_send_part ();
        return;
    }

    g_print ("ASSISTANCE: operation acknowledged\n");
    operation_shutdown (TRUE);
}

static void
violet_assistance_response (gboolean ok, GError *error)
{
    if (!ok) {
        g_printerr ("ASSISTANCE: request failed: %s\n",
                    error ? error->message : "unknown");
        g_clear_error (&error);
        operation_shutdown (FALSE);
        return;
    }

    g_clear_error (&error);
    ctx->xtra_response_ok = TRUE;

    if (!ctx->xtra_indication_seen)
        ctx->timeout_id = g_timeout_add_seconds (
            30, violet_xtra_validity_timeout, NULL);

    violet_assistance_complete ();
}

static void
violet_source_received (
    QmiClientLoc *client,
    QmiIndicationLocGetPredictedOrbitsDataSourceOutput *output,
    gpointer unused)
{
    QmiLocIndicationStatus status;
    guint32 max_file = 0, max_part = 0;
    GArray *servers = NULL;

    if (ctx->xtra_indication_seen)
        return;

    ctx->xtra_indication_seen = TRUE;
    ctx->xtra_indication_ok =
        qmi_indication_loc_get_predicted_orbits_data_source_output_get_indication_status (
            output, &status, NULL) && status == 0;

    if (ctx->xtra_indication_ok) {
        if (qmi_indication_loc_get_predicted_orbits_data_source_output_get_allowed_sizes (
                output, &max_file, &max_part, NULL))
            g_print ("XTRA_SOURCE: max_file=%u max_part=%u\n",
                     max_file, max_part);
        else
            g_print ("XTRA_SOURCE: size limits absent\n");

        if (qmi_indication_loc_get_predicted_orbits_data_source_output_get_server_list (
                output, &servers, NULL))
            g_print ("XTRA_SOURCE: server_count=%u\n",
                     servers->len);
    }

    g_print ("XTRA_SOURCE: accepted=%u\n",
             ctx->xtra_indication_ok);

    violet_assistance_complete ();
}

static void
violet_source_ready (
    QmiClientLoc *client,
    GAsyncResult *res)
{
    QmiMessageLocGetPredictedOrbitsDataSourceOutput *out;
    GError *error = NULL;
    gboolean ok;

    out = qmi_client_loc_get_predicted_orbits_data_source_finish (
        client, res, &error);

    ok = out &&
        qmi_message_loc_get_predicted_orbits_data_source_output_get_result (
            out, &error);

    if (out)
        qmi_message_loc_get_predicted_orbits_data_source_output_unref (out);

    violet_assistance_response (ok, error);
}

static void
violet_source_start (void)
{
    ctx->xtra_validity_indication_id =
        g_signal_connect (
            ctx->client,
            "get-predicted-orbits-data-source",
            G_CALLBACK (violet_source_received), NULL);

    qmi_client_loc_get_predicted_orbits_data_source (
        ctx->client, NULL, 10, ctx->cancellable,
        (GAsyncReadyCallback) violet_source_ready, NULL);
}

static void
violet_utc_received (
    QmiClientLoc *client,
    QmiIndicationLocInjectUtcTimeOutput *output,
    gpointer unused)
{
    QmiLocIndicationStatus status = (QmiLocIndicationStatus) -1;

    if (ctx->xtra_indication_seen)
        return;

    ctx->xtra_indication_seen = TRUE;
    ctx->xtra_indication_ok =
        qmi_indication_loc_inject_utc_time_output_get_indication_status (
            output, &status, NULL) && status == 0;

    g_print ("UTC_INJECT: modem_status=%u accepted=%u\n",
             (guint) status, ctx->xtra_indication_ok);

    violet_assistance_complete ();
}

static void
violet_utc_ready (
    QmiClientLoc *client,
    GAsyncResult *res)
{
    QmiMessageLocInjectUtcTimeOutput *out;
    GError *error = NULL;
    gboolean ok;

    out = qmi_client_loc_inject_utc_time_finish (
        client, res, &error);

    ok = out &&
        qmi_message_loc_inject_utc_time_output_get_result (
            out, &error);

    if (out)
        qmi_message_loc_inject_utc_time_output_unref (out);

    violet_assistance_response (ok, error);
}

static void
violet_utc_start (void)
{
    QmiMessageLocInjectUtcTimeInput *in;
    guint64 uncertainty, utc;
    gchar *end = NULL;
    GError *error = NULL;

    uncertainty = g_ascii_strtoull (
        inject_utc_str, &end, 10);

    if (!inject_utc_str[0] ||
        !g_ascii_isdigit (inject_utc_str[0]) ||
        !end || *end ||
        uncertainty == 0 ||
        uncertainty > G_MAXUINT32) {
        g_printerr ("UTC_INJECT: invalid uncertainty\n");
        operation_shutdown (FALSE);
        return;
    }

    utc = (guint64) (g_get_real_time () / 1000);

    in = qmi_message_loc_inject_utc_time_input_new ();

    if (!qmi_message_loc_inject_utc_time_input_set_utc_time (
            in, utc, &error) ||
        !qmi_message_loc_inject_utc_time_input_set_time_uncertainty (
            in, (guint32) uncertainty, &error)) {
        qmi_message_loc_inject_utc_time_input_unref (in);
        violet_assistance_response (FALSE, error);
        return;
    }

    g_print ("UTC_INJECT: utc_ms=%" G_GUINT64_FORMAT
             " uncertainty_ms=%" G_GUINT64_FORMAT "\n",
             utc, uncertainty);

    ctx->xtra_validity_indication_id =
        g_signal_connect (
            ctx->client, "inject-utc-time",
            G_CALLBACK (violet_utc_received), NULL);

    qmi_client_loc_inject_utc_time (
        ctx->client, in, 10, ctx->cancellable,
        (GAsyncReadyCallback) violet_utc_ready, NULL);

    qmi_message_loc_inject_utc_time_input_unref (in);
}

static void
violet_xtra_received (
    QmiClientLoc *client,
    QmiIndicationLocInjectXtraDataOutput *output,
    gpointer unused)
{
    QmiLocIndicationStatus status = (QmiLocIndicationStatus) -1;
    guint16 part = 0;
    guint64 mask = 0;
    gboolean has_part;

    if (ctx->xtra_indication_seen)
        return;

    has_part =
        qmi_indication_loc_inject_xtra_data_output_get_part_number (
            output, &part, NULL);

    if (has_part && part != ctx->xtra_part) {
        g_printerr ("XTRA_INJECT: unexpected part=%u expected=%u\n",
                    part, ctx->xtra_part);
        return;
    }

    ctx->xtra_indication_seen = TRUE;
    ctx->xtra_indication_ok =
        qmi_indication_loc_inject_xtra_data_output_get_indication_status (
            output, &status, NULL) && status == 0;

    g_print ("XTRA_INJECT: part=%u/%u modem_status=%u"
             " part_number_present=%u accepted=%u\n",
             ctx->xtra_part, ctx->xtra_total_parts,
             (guint) status, has_part,
             ctx->xtra_indication_ok);

    if (qmi_indication_loc_inject_xtra_data_output_get_success_constellation_mask (
            output, &mask, NULL))
        g_print ("XTRA_INJECT: constellation_mask=0x%"
                 G_GINT64_MODIFIER "x\n", mask);

    violet_assistance_complete ();
}

static void
violet_xtra_ready (
    QmiClientLoc *client,
    GAsyncResult *res)
{
    QmiMessageLocInjectXtraDataOutput *out;
    GError *error = NULL;
    gboolean ok;

    out = qmi_client_loc_inject_xtra_data_finish (
        client, res, &error);

    ok = out &&
        qmi_message_loc_inject_xtra_data_output_get_result (
            out, &error);

    if (out)
        qmi_message_loc_inject_xtra_data_output_unref (out);

    violet_assistance_response (ok, error);
}

static void
violet_xtra_send_part (void)
{
    QmiMessageLocInjectXtraDataInput *in;
    GArray *bytes;
    gsize offset, length;
    gboolean ok;
    GError *error = NULL;

    ctx->xtra_response_ok = FALSE;
    ctx->xtra_indication_seen = FALSE;
    ctx->xtra_indication_ok = FALSE;

    offset = ((gsize) ctx->xtra_part - 1) * 1024;
    length = MIN ((gsize) 1024, ctx->xtra_size - offset);

    bytes = g_array_sized_new (
        FALSE, FALSE, sizeof (guint8), length);

    g_array_append_vals (
        bytes, ctx->xtra_data + offset, length);

    in = qmi_message_loc_inject_xtra_data_input_new ();

    ok =
        qmi_message_loc_inject_xtra_data_input_set_total_size (
            in, (guint32) ctx->xtra_size, &error) &&
        qmi_message_loc_inject_xtra_data_input_set_total_parts (
            in, ctx->xtra_total_parts, &error) &&
        qmi_message_loc_inject_xtra_data_input_set_part_number (
            in, ctx->xtra_part, &error) &&
        qmi_message_loc_inject_xtra_data_input_set_part_data (
            in, bytes, &error);

    g_array_unref (bytes);

    if (!ok) {
        qmi_message_loc_inject_xtra_data_input_unref (in);
        violet_assistance_response (FALSE, error);
        return;
    }

    qmi_client_loc_inject_xtra_data (
        ctx->client, in, 10, ctx->cancellable,
        (GAsyncReadyCallback) violet_xtra_ready, NULL);

    qmi_message_loc_inject_xtra_data_input_unref (in);
}

static void
violet_xtra_start (void)
{
    GError *error = NULL;

    if (!g_file_get_contents (
            inject_xtra_file,
            &ctx->xtra_data,
            &ctx->xtra_size, &error)) {
        violet_assistance_response (FALSE, error);
        return;
    }

    if (!ctx->xtra_size ||
        ctx->xtra_size > 4 * 1024 * 1024) {
        g_printerr ("XTRA_INJECT: invalid file size\n");
        operation_shutdown (FALSE);
        return;
    }

    ctx->xtra_part = 1;
    ctx->xtra_total_parts =
        (ctx->xtra_size + 1023) / 1024;

    g_print ("XTRA_INJECT: size=%" G_GSIZE_FORMAT
             " total_parts=%u\n",
             ctx->xtra_size, ctx->xtra_total_parts);

    ctx->xtra_validity_indication_id =
        g_signal_connect (
            ctx->client, "inject-xtra-data",
            G_CALLBACK (violet_xtra_received), NULL);

    violet_xtra_send_part ();
}

static gboolean
noop_cb (gpointer unused)
{
    operation_shutdown (TRUE);
    return G_SOURCE_REMOVE;
}


static gboolean
v7_query_timeout (gpointer unused)
{
    ctx->timeout_id = 0;
    g_printerr ("V7: indication timeout\n");
    operation_shutdown (FALSE);
    return G_SOURCE_REMOVE;
}

static void
v7_query_complete (void)
{
    if (!ctx->v7_response_ok)
        return;

    if (!ctx->v7_indication_seen) {
        if (!ctx->timeout_id)
            ctx->timeout_id = g_timeout_add_seconds (
                10, v7_query_timeout, NULL);
        return;
    }

    operation_shutdown (ctx->v7_indication_ok);
}

static void
v7_service_revision_received (
    QmiClientLoc *client,
    QmiIndicationLocGetServiceRevisionOutput *output,
    gpointer unused)
{
    QmiLocIndicationStatus status;

    if (ctx->v7_indication_seen)
        return;

    ctx->v7_indication_seen = TRUE;

    if (!qmi_indication_loc_get_service_revision_output_get_indication_status (
            output, &status, NULL)) {
        g_printerr ("V7: missing indication status\n");
        v7_query_complete ();
        return;
    }

    g_print ("V7: service-revision status=%u\n", (guint) status);

    if (status != 0) {
        v7_query_complete ();
        return;
    }

    ctx->v7_indication_ok = TRUE;

    {
        guint32 value;
        if (qmi_indication_loc_get_service_revision_output_get_revision (
                output, &value, NULL))
            g_print ("V7: revision=%u\n", (guint) value);
        else
            g_print ("V7: revision=not-reported\n");
    }

    {
        const gchar * value;
        if (qmi_indication_loc_get_service_revision_output_get_measurement_engine_version (
                output, &value, NULL))
            g_print ("V7: measurement_engine_version=%s\n", value);
        else
            g_print ("V7: measurement_engine_version=not-reported\n");
    }

    {
        const gchar * value;
        if (qmi_indication_loc_get_service_revision_output_get_hosted_software_version (
                output, &value, NULL))
            g_print ("V7: hosted_software_version=%s\n", value);
        else
            g_print ("V7: hosted_software_version=not-reported\n");
    }

    {
        const gchar * value;
        if (qmi_indication_loc_get_service_revision_output_get_gnss_software_version (
                output, &value, NULL))
            g_print ("V7: gnss_software_version=%s\n", value);
        else
            g_print ("V7: gnss_software_version=not-reported\n");
    }

    v7_query_complete ();
}

static void
v7_service_revision_ready (
    QmiClientLoc *client,
    GAsyncResult *res,
    gpointer unused)
{
    GError *error = NULL;
    QmiMessageLocGetServiceRevisionOutput *output;

    output = qmi_client_loc_get_service_revision_finish (
        client, res, &error);

    if (!output || !qmi_message_loc_get_service_revision_output_get_result (
            output, &error)) {
        g_printerr ("V7: service-revision request failed: %s\n",
                    error ? error->message : "unknown error");
        g_clear_error (&error);

        if (output)
            qmi_message_loc_get_service_revision_output_unref (output);

        operation_shutdown (FALSE);
        return;
    }

    qmi_message_loc_get_service_revision_output_unref (output);

    ctx->v7_response_ok = TRUE;
    v7_query_complete ();
}

static void
v7_fix_criteria_received (
    QmiClientLoc *client,
    QmiIndicationLocGetFixCriteriaOutput *output,
    gpointer unused)
{
    QmiLocIndicationStatus status;

    if (ctx->v7_indication_seen)
        return;

    ctx->v7_indication_seen = TRUE;

    if (!qmi_indication_loc_get_fix_criteria_output_get_indication_status (
            output, &status, NULL)) {
        g_printerr ("V7: missing indication status\n");
        v7_query_complete ();
        return;
    }

    g_print ("V7: fix-criteria status=%u\n", (guint) status);

    if (status != 0) {
        v7_query_complete ();
        return;
    }

    ctx->v7_indication_ok = TRUE;

    {
        guint32 value;
        if (qmi_indication_loc_get_fix_criteria_output_get_horizontal_accuracy (
                output, &value, NULL))
            g_print ("V7: horizontal_accuracy=%u\n", (guint) value);
        else
            g_print ("V7: horizontal_accuracy=not-reported\n");
    }

    {
        guint32 value;
        if (qmi_indication_loc_get_fix_criteria_output_get_intermediate_report_state (
                output, &value, NULL))
            g_print ("V7: intermediate_report_state=%u\n", (guint) value);
        else
            g_print ("V7: intermediate_report_state=not-reported\n");
    }

    {
        guint32 value;
        if (qmi_indication_loc_get_fix_criteria_output_get_minimum_interval (
                output, &value, NULL))
            g_print ("V7: minimum_interval=%u\n", (guint) value);
        else
            g_print ("V7: minimum_interval=not-reported\n");
    }

    {
        guint32 value;
        if (qmi_indication_loc_get_fix_criteria_output_get_altitude_assumed_configuration (
                output, &value, NULL))
            g_print ("V7: altitude_assumed_configuration=%u\n", (guint) value);
        else
            g_print ("V7: altitude_assumed_configuration=not-reported\n");
    }

    {
        guint32 value;
        if (qmi_indication_loc_get_fix_criteria_output_get_intermediate_report_interval (
                output, &value, NULL))
            g_print ("V7: intermediate_report_interval=%u\n", (guint) value);
        else
            g_print ("V7: intermediate_report_interval=not-reported\n");
    }

    {
        guint32 value;
        if (qmi_indication_loc_get_fix_criteria_output_get_position_report_timeout (
                output, &value, NULL))
            g_print ("V7: position_report_timeout=%u\n", (guint) value);
        else
            g_print ("V7: position_report_timeout=not-reported\n");
    }

    {
        guint8 value;
        if (qmi_indication_loc_get_fix_criteria_output_get_share_position (
                output, &value, NULL))
            g_print ("V7: share_position=%u\n", (guint) value);
        else
            g_print ("V7: share_position=not-reported\n");
    }

    {
        guint32 mode, tbm;

        if (qmi_indication_loc_get_fix_criteria_output_get_power_mode (
                output, &mode, &tbm, NULL))
            g_print ("V7: power_mode=%u tbm_ms=%u\n",
                     mode, tbm);
        else
            g_print ("V7: power_mode=not-reported\n");
    }

    v7_query_complete ();
}

static void
v7_fix_criteria_ready (
    QmiClientLoc *client,
    GAsyncResult *res,
    gpointer unused)
{
    GError *error = NULL;
    QmiMessageLocGetFixCriteriaOutput *output;

    output = qmi_client_loc_get_fix_criteria_finish (
        client, res, &error);

    if (!output || !qmi_message_loc_get_fix_criteria_output_get_result (
            output, &error)) {
        g_printerr ("V7: fix-criteria request failed: %s\n",
                    error ? error->message : "unknown error");
        g_clear_error (&error);

        if (output)
            qmi_message_loc_get_fix_criteria_output_unref (output);

        operation_shutdown (FALSE);
        return;
    }

    qmi_message_loc_get_fix_criteria_output_unref (output);

    ctx->v7_response_ok = TRUE;
    v7_query_complete ();
}

static void
v7_low_power_mode_received (
    QmiClientLoc *client,
    QmiIndicationLocGetLowPowerModeOutput *output,
    gpointer unused)
{
    QmiLocIndicationStatus status;

    if (ctx->v7_indication_seen)
        return;

    ctx->v7_indication_seen = TRUE;

    if (!qmi_indication_loc_get_low_power_mode_output_get_indication_status (
            output, &status, NULL)) {
        g_printerr ("V7: missing indication status\n");
        v7_query_complete ();
        return;
    }

    g_print ("V7: low-power-mode status=%u\n", (guint) status);

    if (status != 0) {
        v7_query_complete ();
        return;
    }

    ctx->v7_indication_ok = TRUE;

    {
        guint8 value;
        if (qmi_indication_loc_get_low_power_mode_output_get_low_power_mode (
                output, &value, NULL))
            g_print ("V7: low_power_mode=%u\n", (guint) value);
        else
            g_print ("V7: low_power_mode=not-reported\n");
    }

    v7_query_complete ();
}

static void
v7_low_power_mode_ready (
    QmiClientLoc *client,
    GAsyncResult *res,
    gpointer unused)
{
    GError *error = NULL;
    QmiMessageLocGetLowPowerModeOutput *output;

    output = qmi_client_loc_get_low_power_mode_finish (
        client, res, &error);

    if (!output || !qmi_message_loc_get_low_power_mode_output_get_result (
            output, &error)) {
        g_printerr ("V7: low-power-mode request failed: %s\n",
                    error ? error->message : "unknown error");
        g_clear_error (&error);

        if (output)
            qmi_message_loc_get_low_power_mode_output_unref (output);

        operation_shutdown (FALSE);
        return;
    }

    qmi_message_loc_get_low_power_mode_output_unref (output);

    ctx->v7_response_ok = TRUE;
    v7_query_complete ();
}

static void
v7_engine_config_received (
    QmiClientLoc *client,
    QmiIndicationLocGetEngineConfigOutput *output,
    gpointer unused)
{
    QmiLocIndicationStatus status;

    if (ctx->v7_indication_seen)
        return;

    ctx->v7_indication_seen = TRUE;

    if (!qmi_indication_loc_get_engine_config_output_get_indication_status (
            output, &status, NULL)) {
        g_printerr ("V7: missing indication status\n");
        v7_query_complete ();
        return;
    }

    g_print ("V7: engine-config status=%u\n", (guint) status);

    if (status != 0) {
        v7_query_complete ();
        return;
    }

    ctx->v7_indication_ok = TRUE;

    {
        guint8 value;
        if (qmi_indication_loc_get_engine_config_output_get_injected_position_control (
                output, &value, NULL))
            g_print ("V7: injected_position_control=%u\n", (guint) value);
        else
            g_print ("V7: injected_position_control=not-reported\n");
    }

    {
        guint8 value;
        if (qmi_indication_loc_get_engine_config_output_get_filter_sv_usage (
                output, &value, NULL))
            g_print ("V7: filter_sv_usage=%u\n", (guint) value);
        else
            g_print ("V7: filter_sv_usage=not-reported\n");
    }

    {
        guint8 value;
        if (qmi_indication_loc_get_engine_config_output_get_store_assistance_data (
                output, &value, NULL))
            g_print ("V7: store_assistance_data=%u\n", (guint) value);
        else
            g_print ("V7: store_assistance_data=not-reported\n");
    }

    {
        guint8 value;
        if (qmi_indication_loc_get_engine_config_output_get_enable_faster_ttff (
                output, &value, NULL))
            g_print ("V7: enable_faster_ttff=%u\n", (guint) value);
        else
            g_print ("V7: enable_faster_ttff=not-reported\n");
    }

    v7_query_complete ();
}

static void
v7_engine_config_ready (
    QmiClientLoc *client,
    GAsyncResult *res,
    gpointer unused)
{
    GError *error = NULL;
    QmiMessageLocGetEngineConfigOutput *output;

    output = qmi_client_loc_get_engine_config_finish (
        client, res, &error);

    if (!output || !qmi_message_loc_get_engine_config_output_get_result (
            output, &error)) {
        g_printerr ("V7: engine-config request failed: %s\n",
                    error ? error->message : "unknown error");
        g_clear_error (&error);

        if (output)
            qmi_message_loc_get_engine_config_output_unref (output);

        operation_shutdown (FALSE);
        return;
    }

    qmi_message_loc_get_engine_config_output_unref (output);

    ctx->v7_response_ok = TRUE;
    v7_query_complete ();
}

void
qmicli_loc_run (QmiDevice    *device,
                QmiClientLoc *client,
                GCancellable *cancellable)
{
    /* Initialize context */
    ctx = g_slice_new0 (Context);
    ctx->device = g_object_ref (device);
    ctx->client = g_object_ref (client);
    ctx->cancellable = g_object_ref (cancellable);

    if (get_xtra_source_flag) {
        violet_source_start ();
        return;
    }

    if (inject_utc_str) {
        violet_utc_start ();
        return;
    }

    if (inject_xtra_file) {
        violet_xtra_start ();
        return;
    }

    if (get_xtra_validity_flag) {
        violet_xtra_validity_start ();
        return;
    }

    if (monitor_secs || diagnose_secs) {
        follow_position_report_flag = TRUE;
        follow_gnss_sv_info_flag = TRUE;
        follow_nmea_flag = TRUE;

        ctx->monitoring_step = MONITORING_STEP_FIRST;
        monitoring_step_run ();
        return;
    }

#if defined HAVE_QMI_MESSAGE_LOC_START
    if (start_flag) {
        QmiMessageLocStartInput *input;

        input = qmi_message_loc_start_input_new ();
        qmi_message_loc_start_input_set_session_id (input, (guint8) session_id, NULL);
        qmi_message_loc_start_input_set_intermediate_report_state (input, QMI_LOC_INTERMEDIATE_REPORT_STATE_ENABLE, NULL);
        qmi_message_loc_start_input_set_minimum_interval_between_position_reports (input, 1000, NULL);
        qmi_message_loc_start_input_set_fix_recurrence_type (input, QMI_LOC_FIX_RECURRENCE_TYPE_REQUEST_PERIODIC_FIXES, NULL);
        qmi_client_loc_start (ctx->client,
                              input,
                              10,
                              ctx->cancellable,
                              (GAsyncReadyCallback) start_ready,
                              NULL);
        qmi_message_loc_start_input_unref (input);
        return;
    }
#endif

#if defined HAVE_QMI_MESSAGE_LOC_STOP
    if (stop_flag) {
        QmiMessageLocStopInput *input;

        input = qmi_message_loc_stop_input_new ();
        qmi_message_loc_stop_input_set_session_id (input, (guint8) session_id, NULL);
        qmi_client_loc_stop (ctx->client,
                             input,
                             10,
                             ctx->cancellable,
                             (GAsyncReadyCallback) stop_ready,
                             NULL);
        qmi_message_loc_stop_input_unref (input);
        return;
    }
#endif

#if defined HAVE_QMI_MESSAGE_LOC_DELETE_ASSISTANCE_DATA
    if (delete_assistance_data_flag) {
        QmiMessageLocDeleteAssistanceDataInput *input;

        input = qmi_message_loc_delete_assistance_data_input_new ();
        qmi_message_loc_delete_assistance_data_input_set_delete_all (input, TRUE, NULL);
        qmi_client_loc_delete_assistance_data (ctx->client,
                                               input,
                                               10,
                                               ctx->cancellable,
                                               (GAsyncReadyCallback) delete_assistance_data_ready,
                                               NULL);
        qmi_message_loc_delete_assistance_data_input_unref (input);
        return;
    }
#endif

#if defined HAVE_QMI_MESSAGE_LOC_GET_NMEA_TYPES
    if (get_nmea_types_flag) {
        qmi_client_loc_get_nmea_types (ctx->client,
                                       NULL,
                                       10,
                                       ctx->cancellable,
                                       (GAsyncReadyCallback) get_nmea_types_ready,
                                       NULL);
        return;
    }
#endif

#if defined HAVE_QMI_MESSAGE_LOC_SET_NMEA_TYPES
    if (set_nmea_types_str) {
        g_autoptr(QmiMessageLocSetNmeaTypesInput) input = NULL;

        g_debug ("Asynchronously setting APN type...");
        input = set_nmea_types_input_create (set_nmea_types_str);
        if (!input) {
            operation_shutdown (FALSE);
            return;
        }
        qmi_client_loc_set_nmea_types (ctx->client,
                                       input,
                                       10,
                                       ctx->cancellable,
                                       (GAsyncReadyCallback)set_nmea_types_ready,
                                       NULL);
        return;
    }
#endif

#if defined HAVE_QMI_MESSAGE_LOC_GET_OPERATION_MODE
    if (get_operation_mode_flag) {
        qmi_client_loc_get_operation_mode (ctx->client,
                                           NULL,
                                           10,
                                           ctx->cancellable,
                                           (GAsyncReadyCallback) get_operation_mode_ready,
                                           NULL);
        return;
    }
#endif

#if defined HAVE_QMI_MESSAGE_LOC_SET_OPERATION_MODE
    if (set_operation_mode_str) {
        g_autoptr(QmiMessageLocSetOperationModeInput) input = NULL;

        g_debug ("Asynchronously setting operation mode...");
        input = set_operation_mode_input_create (set_operation_mode_str);
        if (!input) {
            operation_shutdown (FALSE);
            return;
        }
        ctx->set_operation_mode_indication_id =
            g_signal_connect (
                ctx->client,
                "set-operation-mode",
                G_CALLBACK (set_operation_mode_received),
                NULL);

        qmi_client_loc_set_operation_mode (ctx->client,
                                           input,
                                           10,
                                           ctx->cancellable,
                                           (GAsyncReadyCallback)set_operation_mode_ready,
                                           NULL);
        return;
    }
#endif

#if defined HAVE_QMI_MESSAGE_LOC_GET_ENGINE_LOCK
    if (get_engine_lock_flag) {
        qmi_client_loc_get_engine_lock (ctx->client,
                                        NULL,
                                        10,
                                        ctx->cancellable,
                                        (GAsyncReadyCallback) get_engine_lock_ready,
                                        NULL);
        return;
    }
#endif

#if defined HAVE_QMI_MESSAGE_LOC_SET_ENGINE_LOCK
    if (set_engine_lock_str) {
        g_autoptr(QmiMessageLocSetEngineLockInput) input = NULL;

        g_debug ("Asynchronously setting engine lock...");
        input = set_engine_lock_input_create (set_engine_lock_str);
        if (!input) {
            operation_shutdown (FALSE);
            return;
        }
        qmi_client_loc_set_engine_lock (ctx->client,
                                        input,
                                        10,
                                        ctx->cancellable,
                                        (GAsyncReadyCallback)set_engine_lock_ready,
                                        NULL);
        return;
    }
#endif

#if (defined HAVE_QMI_INDICATION_LOC_POSITION_REPORT || \
     defined HAVE_QMI_INDICATION_LOC_GNSS_SV_INFO ||    \
     defined HAVE_QMI_INDICATION_LOC_NMEA) &&           \
    defined HAVE_QMI_MESSAGE_LOC_REGISTER_EVENTS
    if (get_position_report_flag || get_gnss_sv_info_flag || follow_position_report_flag || follow_gnss_sv_info_flag || follow_nmea_flag) {
        /* All the remaining actions require monitoring */
        ctx->monitoring_step = MONITORING_STEP_FIRST;
        monitoring_step_run ();
        return;
    }
#endif


    if (v7_service_revision_flag) {

        ctx->v7_indication_id = g_signal_connect (
            ctx->client,
            "get-service-revision",
            G_CALLBACK (v7_service_revision_received),
            NULL);

        qmi_client_loc_get_service_revision (
            ctx->client,
            NULL,
            10,
            ctx->cancellable,
            (GAsyncReadyCallback) v7_service_revision_ready,
            NULL);

        return;
    }

    if (v7_fix_criteria_flag) {

        ctx->v7_indication_id = g_signal_connect (
            ctx->client,
            "get-fix-criteria",
            G_CALLBACK (v7_fix_criteria_received),
            NULL);

        qmi_client_loc_get_fix_criteria (
            ctx->client,
            NULL,
            10,
            ctx->cancellable,
            (GAsyncReadyCallback) v7_fix_criteria_ready,
            NULL);

        return;
    }

    if (v7_low_power_mode_flag) {

        ctx->v7_indication_id = g_signal_connect (
            ctx->client,
            "get-low-power-mode",
            G_CALLBACK (v7_low_power_mode_received),
            NULL);

        qmi_client_loc_get_low_power_mode (
            ctx->client,
            NULL,
            10,
            ctx->cancellable,
            (GAsyncReadyCallback) v7_low_power_mode_ready,
            NULL);

        return;
    }

    if (v7_engine_config_flag) {

        QmiMessageLocGetEngineConfigInput *input;

        input = qmi_message_loc_get_engine_config_input_new ();

        if (!qmi_message_loc_get_engine_config_input_set_configuration_mask (
                input, 0x0000000F, NULL)) {
            qmi_message_loc_get_engine_config_input_unref (input);
            operation_shutdown (FALSE);
            return;
        }

        ctx->v7_indication_id = g_signal_connect (
            ctx->client,
            "get-engine-config",
            G_CALLBACK (v7_engine_config_received),
            NULL);

        qmi_client_loc_get_engine_config (
            ctx->client,
            input,
            10,
            ctx->cancellable,
            (GAsyncReadyCallback) v7_engine_config_ready,
            NULL);

        qmi_message_loc_get_engine_config_input_unref (input);

        return;
    }

    /* Just client allocate/release? */
    if (noop_flag) {
        g_idle_add (noop_cb, NULL);
        return;
    }

    g_warn_if_reached ();
}

#endif /* HAVE_QMI_SERVICE_LOC */
