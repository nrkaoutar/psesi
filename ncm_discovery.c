// ncm discvery - super simple - v1
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include <unistd.h>

#include <libusb.h>

#include "ncm_types.h"      // enums/structs (topology model)
#include "usb_intf.h"       // protocole USB (MBC_REPORT_PROBE, structures ep1o_m/ep1i_m)
#include "eeprom-probe.h"   // struct eeprom_probe, PROBE_ATX/PCIE/SMALL

// --- paramètres USB identiques à soc_conso.c ---
#define NCM_USB_VID 0x04d8
#define NCM_USB_PID 0x4544
#define NCM_USB_IFACE 0
#define USB_TIMEOUT_MS 1000
#define MAX_PROBES 16

// --- codes retour ---
enum {
    NCM_OK = 0,
    NCM_ERR_INVALID_ARG = -1,
    NCM_ERR_USB = -2,
    NCM_ERR_PROTOCOL = -3,
    NCM_ERR_NO_MEMORY = -4,
    NCM_ERR_NOT_FOUND = -5
};

/*
 * Un SEUL tableau d'observables pour tout le monde .
 * On se base sur ce que soc_conso.c calcule/affiche pour ATX/PCIE :
 * voltage, current, energy. (temp existe pour PROBE_SMALL mais on ignore en v1)
 */
static const ncm_observable_desc_t OBS_DEFAULT[] = {
    { NCM_OBS_VOLTAGE_V },
    { NCM_OBS_CURRENT_A },
    { NCM_OBS_ENERGY_J }
};

/*
 * convertir eep_type -> ncm_probe_kind_t (selon l'enum)
 * - ATX/PCIE: ok
 * - SMALL: enum n’a pas SMALL => UNKNOWN (v1)
 */
static ncm_probe_kind_t probe_kind_from_eep(uint8_t eep_type)
{
    switch (eep_type) {
        case PROBE_ATX:  return NCM_PROBE_KIND_ATX;
        case PROBE_PCIE: return NCM_PROBE_KIND_PCIE;
        case PROBE_SMALL:return NCM_PROBE_KIND_UNKNOWN; // v1 simple - on mesure pas la température
        default:         return NCM_PROBE_KIND_UNKNOWN;
    }
}


static int chain_id_from_bus_hw(uint8_t bus_hw)
{
    if (bus_hw == 1) return 0; // i2c1
    if (bus_hw == 2) return 1; // i2c2
    return -1;
}

/*
 * Fonction clé inspirée directement de report_probe() dans soc_conso.c :
 * - on envoie MBC_REPORT_PROBE avec (slot, offset, len)
 * - on reçoit MBS_PROBE_REPORT avec un chunk pr_data[32]
 * - on recopie jusqu'à reconstruire struct eeprom_probe complète
 *
 * Retour:
 *  - NCM_OK
 *  - NCM_ERR_NOT_FOUND si pas de probe à ce slot (MBS_GEN_ERR)
 *  - autre erreur si USB/protocole
 */
static int read_probe_eeprom(libusb_device_handle *dev,
                             uint8_t slot,
                             struct eeprom_probe *out_eep,
                             uint8_t *out_pr_index)
{
    uint8_t *dst = (uint8_t *)out_eep;
    int offset = 0;
    int remaining = (int)sizeof(struct eeprom_probe);

    while (remaining > 0) {
        struct ep1o_m usb_o;
        struct ep1i_m usb_i;
        int r, s;

        memset(&usb_o, 0, sizeof(usb_o));
        memset(&usb_i, 0, sizeof(usb_i));

        // commande REPORT_PROBE
        usb_o.mbc_cmd = MBC_REPORT_PROBE;
        usb_o.mbc_u.r_probe.pc_index  = slot;
        usb_o.mbc_u.r_probe.pc_offset = (uint8_t)offset;
        usb_o.mbc_u.r_probe.pc_len    = (uint8_t)((remaining > 32) ? 32 : remaining);

        // envoi EP1 OUT
        s = 0;
        r = libusb_interrupt_transfer(dev,
                                      (EP_I | LIBUSB_ENDPOINT_OUT),
                                      (unsigned char *)&usb_o,
                                      (int)sizeof(usb_o),
                                      &s, USB_TIMEOUT_MS);
        if (r != 0 || s != (int)sizeof(usb_o)) {
            return NCM_ERR_USB;
        }

        // réception EP1 IN
        s = 0;
        r = libusb_interrupt_transfer(dev,
                                      (EP_I | LIBUSB_ENDPOINT_IN),
                                      (unsigned char *)&usb_i,
                                      (int)sizeof(usb_i),
                                      &s, USB_TIMEOUT_MS);
        if (r != 0 || s != (int)sizeof(usb_i)) {
            return NCM_ERR_USB;
        }

        // si erreur générique => pas de probe (soc_conso.c fait pareil)
        if (usb_i.mbs_status == MBS_GEN_ERR) {
            return NCM_ERR_NOT_FOUND;
        }

        // on attend une réponse "probe report"
        if (usb_i.mbs_status != MBS_PROBE_REPORT) {
            return NCM_ERR_PROTOCOL;
        }

        // recopie du chunk
        memcpy(dst + offset, usb_i.mbs_u.r_probe.pr_data, usb_i.mbs_u.r_probe.pr_len);

        if (out_pr_index) {
            *out_pr_index = usb_i.mbs_u.r_probe.pr_index;
        }

        offset += usb_i.mbs_u.r_probe.pr_len;
        remaining -= usb_i.mbs_u.r_probe.pr_len;
    }

    return NCM_OK;
}

/*
 * Append d'une probe dans une chain:
 * la struct a "const ncm_probe_t *probes", donc on stocke en mémoire allouée,
 * puis on assigne le pointeur (cast pour realloc).
 */
static int append_probe(ncm_i2c_chain_t *chain, const ncm_probe_t *p)
{
    ncm_probe_t *arr = (ncm_probe_t *)(uintptr_t)chain->probes;
    ncm_probe_t *new_arr = realloc(arr, (chain->probe_count + 1) * sizeof(ncm_probe_t));
    if (!new_arr) return NCM_ERR_NO_MEMORY;

    new_arr[chain->probe_count] = *p; // copie de struct (channels pointer conservé)
    chain->probes = new_arr;
    chain->probe_count++;
    return NCM_OK;
}

/*
 * Construire channels[] + is_used exactement comme soc_conso.c:
 * - ATX: 2 PAC195x => 8 channels bruts
 * - PCIE: 1 PAC195x => 4 channels
 * - SMALL: 1 channel (v1)
 */
static int build_channels(const struct eeprom_probe *eep, ncm_probe_t *probe)
{
    if (eep->eep_type == PROBE_PCIE) {
        size_t n = 4;
        ncm_channel_t *chs = calloc(n, sizeof(ncm_channel_t));
        if (!chs) return NCM_ERR_NO_MEMORY;

        for (size_t i = 0; i < n; i++) {
            uint16_t shuntc = eep->u.pac[0].eep_ch[i].ch_shuntc;
            uint16_t vcal   = eep->u.pac[0].eep_ch[i].ch_vcal;

            chs[i].channel_id = (uint32_t)i;
            chs[i].is_used = (shuntc != 0 && vcal != 0);  // soc_conso.c
            chs[i].rail_kind = NCM_RAIL_KIND_UNKNOWN;

            chs[i].supported_observables = OBS_DEFAULT;
            chs[i].supported_observable_count = sizeof(OBS_DEFAULT) / sizeof(OBS_DEFAULT[0]);
        }

        probe->channels = chs;
        probe->channel_count = n;
        return NCM_OK;
    }

    if (eep->eep_type == PROBE_ATX) {
        size_t n = 8;
        ncm_channel_t *chs = calloc(n, sizeof(ncm_channel_t));
        if (!chs) return NCM_ERR_NO_MEMORY;

        for (size_t idx = 0; idx < n; idx++) {
            size_t pac_i = idx / 4;
            size_t ch_i  = idx % 4;

            uint16_t shuntc = eep->u.pac[pac_i].eep_ch[ch_i].ch_shuntc;
            uint16_t vcal   = eep->u.pac[pac_i].eep_ch[ch_i].ch_vcal;

            chs[idx].channel_id = (uint32_t)idx;
            chs[idx].is_used = (shuntc != 0 && vcal != 0); // soc_conso.c
            chs[idx].rail_kind = NCM_RAIL_KIND_UNKNOWN;

            chs[idx].supported_observables = OBS_DEFAULT;
            chs[idx].supported_observable_count = sizeof(OBS_DEFAULT) / sizeof(OBS_DEFAULT[0]);
        }

        probe->channels = chs;
        probe->channel_count = n;
        return NCM_OK;
    }

    if (eep->eep_type == PROBE_SMALL) {
        size_t n = 1;
        ncm_channel_t *chs = calloc(n, sizeof(ncm_channel_t));
        if (!chs) return NCM_ERR_NO_MEMORY;

        bool used = (eep->u.small.ees_shuntc != 0 && eep->u.small.ees_vcal != 0);

        chs[0].channel_id = 0;
        chs[0].is_used = used;
        chs[0].rail_kind = NCM_RAIL_KIND_UNKNOWN;

        chs[0].supported_observables = OBS_DEFAULT;
        chs[0].supported_observable_count = sizeof(OBS_DEFAULT) / sizeof(OBS_DEFAULT[0]);

        probe->channels = chs;
        probe->channel_count = n;
        return NCM_OK;
    }

    return NCM_ERR_PROTOCOL;
}


int ncm_discover_current_node(const ncm_node_t **out_node)
{
    if (!out_node) return NCM_ERR_INVALID_ARG;
    *out_node = NULL;

    libusb_context *ctx = NULL;
    libusb_device_handle *dev = NULL;

    // init libusb
    if (libusb_init(&ctx) < 0) return NCM_ERR_USB;

    // open device (comme soc_conso.c)
    dev = libusb_open_device_with_vid_pid(ctx, NCM_USB_VID, NCM_USB_PID);
    if (!dev) { libusb_exit(ctx); return NCM_ERR_USB; }

    // claim interface 0
    if (libusb_claim_interface(dev, NCM_USB_IFACE) != 0) {
        libusb_close(dev);
        libusb_exit(ctx);
        return NCM_ERR_USB;
    }

    // allouer node + main board
    ncm_node_t *node = calloc(1, sizeof(ncm_node_t));
    ncm_main_board_t *mb = calloc(1, sizeof(ncm_main_board_t));
    if (!node || !mb) {
        free(node); free(mb);
        libusb_release_interface(dev, NCM_USB_IFACE);
        libusb_close(dev);
        libusb_exit(ctx);
        return NCM_ERR_NO_MEMORY;
    }

    // node_name (le type est const char*, on strdup)
    char host[128];
    if (gethostname(host, sizeof(host)) != 0) {
        strncpy(host, "unknown-node", sizeof(host) - 1);
        host[sizeof(host) - 1] = '\0';
    }
    node->node_name = strdup(host);
    node->main_board = mb;

    // init main board
    mb->id = 0;
    mb->sampling_rate_hz = 0;
    mb->n_samples = 0;
    mb->i2c1 = NULL;
    mb->i2c2 = NULL;

    // scanner les probes 0..15 (comme soc_conso.c)
    for (int slot = 0; slot < MAX_PROBES; slot++) {

        struct eeprom_probe eep;
        uint8_t pr_index = 0;
        memset(&eep, 0, sizeof(eep));

        int rc = read_probe_eeprom(dev, (uint8_t)slot, &eep, &pr_index);

        if (rc == NCM_ERR_NOT_FOUND) {
            break; // stop au premier slot vide
        }
        if (rc != NCM_OK) {
            // on échoue proprement
            libusb_release_interface(dev, NCM_USB_IFACE);
            libusb_close(dev);
            libusb_exit(ctx);
            ncm_free_node(node);
            return rc;
        }

        // extraire probe_id + bus (usb_intf.h)
        uint8_t probe_id = (uint8_t)(pr_index & MBS_PR_INDEX_INDEX_MASK);
        uint8_t bus_hw   = (uint8_t)((pr_index & MBS_PR_INDEX_BUS_MASK) >> 4);

        int chain_id = chain_id_from_bus_hw(bus_hw);
        if (chain_id < 0) continue; // bus inconnu

        // construire une probe
        ncm_probe_t p;
        memset(&p, 0, sizeof(p));
        p.probe_id = probe_id;
        p.kind = probe_kind_from_eep(eep.eep_type);
        p.sampling_rate_hz = 0;

        // construire channels[]
        int rc2 = build_channels(&eep, &p);
        if (rc2 != NCM_OK) {
            libusb_release_interface(dev, NCM_USB_IFACE);
            libusb_close(dev);
            libusb_exit(ctx);
            ncm_free_node(node);
            return rc2;
        }

        // créer chain i2c1 / i2c2 si nécessaire
        if (chain_id == 0 && mb->i2c1 == NULL) {
            ncm_i2c_chain_t *c = calloc(1, sizeof(ncm_i2c_chain_t));
            if (!c) { ncm_free_node(node); return NCM_ERR_NO_MEMORY; }
            c->chain_id = 0;
            c->sampling_rate_hz = 0;
            c->probes = NULL;
            c->probe_count = 0;
            mb->i2c1 = c;
        }
        if (chain_id == 1 && mb->i2c2 == NULL) {
            ncm_i2c_chain_t *c = calloc(1, sizeof(ncm_i2c_chain_t));
            if (!c) { ncm_free_node(node); return NCM_ERR_NO_MEMORY; }
            c->chain_id = 1;
            c->sampling_rate_hz = 0;
            c->probes = NULL;
            c->probe_count = 0;
            mb->i2c2 = c;
        }

        // append probe dans la bonne chaîne
        if (chain_id == 0) {
            int rca = append_probe((ncm_i2c_chain_t *)(uintptr_t)mb->i2c1, &p);
            if (rca != NCM_OK) { ncm_free_node(node); return rca; }
        } else {
            int rca = append_probe((ncm_i2c_chain_t *)(uintptr_t)mb->i2c2, &p);
            if (rca != NCM_OK) { ncm_free_node(node); return rca; }
        }


    }

    // fermeture USB
    libusb_release_interface(dev, NCM_USB_IFACE);
    libusb_close(dev);
    libusb_exit(ctx);

    // retour
    *out_node = node;
    return NCM_OK;
}

/*
 * Libération mémoire
 */
void ncm_free_node(const ncm_node_t *node_const)
{
    if (!node_const) return;

    ncm_node_t *node = (ncm_node_t *)(uintptr_t)node_const;
    ncm_main_board_t *mb = (ncm_main_board_t *)(uintptr_t)node->main_board;

    const ncm_i2c_chain_t *chains[2] = {
        mb ? mb->i2c1 : NULL,
        mb ? mb->i2c2 : NULL
    };

    for (int i = 0; i < 2; i++) {
        const ncm_i2c_chain_t *c_const = chains[i];
        if (!c_const) continue;

        ncm_i2c_chain_t *c = (ncm_i2c_chain_t *)(uintptr_t)c_const;

        ncm_probe_t *probes = (ncm_probe_t *)(uintptr_t)c->probes;
        for (size_t p = 0; p < c->probe_count; p++) {
            // channels[] a été alloué avec calloc dans build_channels()
            free((void *)probes[p].channels);
        }
        free(probes);
        free(c);
    }

    free((void *)node->node_name);
    free(mb);
    free(node);
}

int main(void) {
        printf(" --- Lancement du test de découverte NCM --- ");
        const ncm_node_t *test_node = NULL;
        int result = ncm_discover_current_node(&test_node);
        printf("Fin du test. Code retour : %d\n", result);
        return 0;
}