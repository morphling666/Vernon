use proc_macro::TokenStream;
use syn::{parse::Parser, parse_macro_input, Attribute, DeriveInput, ItemFn};
use quote::quote;

// customed attr example
// #[proc_macro_attribute]
// pub fn system_trait(attr: TokenStream, input: TokenStream) -> TokenStream {
//     let mut ast = parse_macro_input!(input as DeriveInput);
//     let name = &ast.ident;
//     match &mut ast.data {
//         syn::Data::Struct(ref mut struct_data) => {           
//             match &mut struct_data.fields {
//                 syn::Fields::Named(fields) => {
//                     fields
//                         .named
//                         .push(syn::Field::parse_named.parse2(quote! { func_map: HashMap<String, Box<dyn FnMut() + 'a>> }).unwrap());
//                 }   
//                 _ => {
//                     ()
//                 }
//             }
//             return quote! {
//                 #ast
//                 impl<'a> SystemTrait<'a> for #name<'a> {
//                     fn func_map_mut(&mut self) -> &mut HashMap<String, Box<dyn FnMut() + 'a>> {
//                         &mut self.func_map
//                     }
//                     fn func_map(&self) -> &HashMap<String, Box<dyn FnMut() + 'a>> {
//                         &self.func_map
//                     }
//                 }
//             }.into();
//         }
//         _ => panic!("`system_trait` has to be used with structs "),
//     }

// }

// customed derive example
#[proc_macro_derive(Event)]
pub fn event_derive(input: TokenStream) -> TokenStream {
    let ast = parse_macro_input!(input as DeriveInput);
    let name = &ast.ident;
    let gen = quote! {
        impl Event for #name {

        }
    };
    gen.into()
}

#[proc_macro_derive(Component)]
pub fn component_derive(input: TokenStream) -> TokenStream {
    let ast = parse_macro_input!(input as DeriveInput);
    let name = &ast.ident;
    let gen = quote! {
        impl Component for #name {

        }
    };
    gen.into()
}

#[proc_macro_attribute]
pub fn sched_label(attr: TokenStream, input: TokenStream) -> TokenStream {
    let ast = parse_macro_input!(input as ItemFn);
    let args_parsed = syn::punctuated::Punctuated::<syn::Path, syn::Token![,]>::parse_terminated.parse(attr).unwrap();
    let mut ident_list = vec![];
    for path in args_parsed.iter() {
        dbg!(path.get_ident());
        if let Some(ident) = path.get_ident() {
            ident_list.push(ident);
        }
    }
    let param = &ast.sig.inputs;
    // let ret = &ast.sig.output;
    let name = &ast.sig.ident;
    let code_block = *ast.block;
    dbg!(name);
    let gen = quote! {
        pub fn #name<'a>(#param) -> SystemBox<'a> {
            // let mut sys = #code_block;
            let sys = Arc::new(Mutex::new(#code_block));
            let start_sys = Arc::clone(&sys);
            let fixed_update_sys = Arc::clone(&sys);
            let update_sys = Arc::clone(&sys);
            #(let #ident_list = Arc::clone(&sys);)*
            let mut sys_box = SystemBox::new(sys);
            sys_box.register_func("update", move || {
                update_sys.lock().unwrap().update();
            });
            sys_box.register_func("fixed_update", move || {
                fixed_update_sys.lock().unwrap().fixed_update();
            });
            sys_box.register_func("startup", move || {
                start_sys.lock().unwrap().startup();
            });
            #(sys_box.register_func(stringify!(#ident_list), move || {
                #ident_list.lock().unwrap().#ident_list();
            });)*
            sys_box
        }
    };
    gen.into()

}